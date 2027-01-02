//! A USB host on D+ and D−, which a test drives through `async` methods.
//!
//! Written from the USB 2.0 specification of 27 April 2000. The host runs
//! as a task of its own. Once it has reset the bus, it divides time into
//! frames of 1 ms and starts each with a start-of-frame packet, whatever
//! else goes on (sections 8.4.3 and 10.2.3), so that the function on the
//! bus does not suspend. The frame number counts up from 0 after each reset
//! and rolls over after 7FFh (section 8.3.3).
//!
//! At low speed, which [`Host::low_speed`] is for, each frame starts with a
//! keep-alive instead (section 11.8.4.1), packets carry 8 bytes at most, and
//! there are only control and interrupt transfers (sections 5.6.4 and 5.8.4).
//! The test says which speed the bus has, as the host does not look at the
//! pull-ups.
//!
//! [`Host::high_speed`] is for a device that may be capable of high speed. Each
//! reset finds out whether it is, and the bus is at full speed if not:
//! [`Host::speed`] says which. At high speed the host divides time into
//! microframes of 125 µs, and eight in a row have the same frame number
//! (section 8.4.3.1). Packets carry up to 512 bytes, or 1024 for isochronous
//! and interrupt endpoints.
//!
//! The transactions that tests ask for go out in the order asked, between
//! the start-of-frame packets. A transaction waits:
//!
//! - until 10 ms after the end of a reset, the reset recovery time TRSTRCY
//!   (sections 7.1.7.5 and 9.2.6.2).
//! - until the next frame, if it might not end 42 bit times before the next
//!   start-of-frame packet. That is a more conservative rule than the
//!   prediction of section 11.3, which it allows. At high speed it is the next
//!   microframe and 560 bit times (section 11.2.5).
//!
//! Transactions are those of [`microsim_proto::usb::transaction`]: SETUP,
//! OUT and IN, with their handshakes and data toggles, and isochronous OUT and
//! IN, which have neither. Below them, a test
//! can [exchange](Host::exchange) raw packets, malformed or out of order,
//! to make transactions of its own. On top of them, the
//! host runs control, bulk and interrupt transfers, the standard requests
//! of section 9.4, whose descriptors [`descriptor`] reads, and
//! enumeration. [`cdc`] has the serial port of a device that is one, and
//! [`msc`] the disk. Attach and detach are not modelled: a disconnect faults.
//!
//! A test can suspend the bus, which stops the frames, and resume it
//! (section 7.1.7.7). While the bus is suspended, the host takes over a
//! device's remote wakeup as soon as it hears it, well within the 1 ms
//! that TURSM allows, and resumes the bus. After a resume, frames start
//! again within 1 ms, with their numbers going on from where they stopped,
//! which the specification leaves to the host. Transactions wait for the
//! 10 ms of resume recovery, TRSMRCY.

use std::collections::VecDeque;
use std::pin::Pin;

use microsim_core::sim::{Builder, Signal, State, TaskCx, Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::{HIGH_SPEED_MAX_DATA, MAX_DATA, Packet, PacketError};
use microsim_proto::usb::transaction::{self, Endpoint, Failure, LOW_SPEED_MAX_PACKET, MAX_PACKET};
use microsim_proto::usb::{Connection, Event, Pins, Speed};

pub mod cdc;
mod control;
pub mod descriptor;
mod enumerate;
pub mod msc;
mod request;
#[cfg(test)]
mod tests;
mod transfer;

pub use control::{ControlError, Stage};
pub use enumerate::Enumerated;
pub use request::{Recipient, RequestError};
pub use transfer::TransferError;

/// TFRAME, the time from one start-of-frame packet to the next (section
/// 7.1.12).
const FRAME: Time = Time::from_ms(1);

/// The time from one start-of-frame packet to the next at high speed (section
/// 7.1.12).
const MICROFRAME: Time = Time::from_us(125);

/// The microframes that have the same frame number (section 8.4.3.1).
const MICROFRAMES: u16 = 8;

/// The frame numbers: 11 bits (section 8.3.3).
const FRAME_NUMBERS: u16 = 0x800;

/// The most data that a packet of a bulk endpoint carries at high speed
/// (section 5.8.3).
pub const HIGH_SPEED_MAX_PACKET: usize = 512;

/// TRSTRCY, the time after a reset in which the host leaves the function
/// to recover (section 7.1.7.5).
const RESET_RECOVERY: Time = Time::from_ms(10);

/// TRSMRCY, the time after a resume in which the host leaves the function
/// to recover (section 7.1.7.7).
const RESUME_RECOVERY: Time = Time::from_ms(10);

/// The time from one start-of-frame packet to the next at `speed`.
const fn frame_length(speed: Speed) -> Time {
    match speed {
        Speed::Low | Speed::Full => FRAME,
        Speed::High => MICROFRAME,
    }
}

/// The bit times of a frame at `speed`, or of a microframe.
const fn frame_bits(speed: Speed) -> u64 {
    match speed {
        Speed::Low | Speed::Full => speed.bit_rate() / 1000,
        Speed::High => speed.bit_rate() / 8000,
    }
}

/// The bit times before the next start-of-frame packet by which a
/// transaction must have ended. A host may not start a packet later than
/// bit time 42 before it, and a function's packet must end by bit time 41
/// (sections 11.3.1 and 11.3.3). They are of full speed on a low-speed bus too.
const END_OF_FRAME: u64 = 42;

/// EOF1, the same at high speed (table 11-3).
const HIGH_SPEED_END_OF_FRAME: u64 = 560;

/// The most bit times between two packets of a transaction: a host waits
/// 18 for a response before it gives up (section 7.1.19.1).
const GAP: u64 = 18;

/// The same at high speed (section 7.1.19.2).
const HIGH_SPEED_GAP: u64 = 736;

/// The bit times of an EOP: two of SE0 and one of J (section 7.1.13.2).
const EOP: u64 = 3;

/// The bit times that SYNC and the EOP of a packet take at high speed (sections
/// 7.1.10 and 7.1.13.2.2).
const HIGH_SPEED_SYNC_AND_EOP: u64 = 32 + 8;

const TOO_LONG: &str = "USB, a data packet longer than the endpoint's maximum packet size";

/// A USB host. Its methods are for use inside tasks, and each returns once
/// the host has done what it asked. Clones are handles on the same host,
/// for tasks of their own.
#[derive(Clone)]
pub struct Host {
    cx: TaskCx,
    pins: Pins,
    /// What the bus is at before the first reset.
    speed: Speed,
    shared: State<Shared>,
    requested: Signal,
    answered: Signal,
}

/// What the handles and the host's task share.
#[derive(Default)]
struct Shared {
    /// The number of the next request.
    next: u64,
    /// Requests the task has yet to start, oldest first, each with its
    /// number.
    queue: VecDeque<(u64, Request)>,
    /// Answers that their requests have yet to take, each with the number
    /// of its request.
    answers: Vec<(u64, Answer)>,
    /// When the next frame starts, while there are frames: from the first
    /// reset, and not while the bus is suspended.
    next_frame: Option<Time>,
    /// Whether the bus is suspended.
    suspended: bool,
    /// What the bus has been at since the last reset, if there was one.
    speed: Option<Speed>,
}

/// A step of an exchange of raw packets, which [`Host::exchange`] makes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Exchange {
    /// Send the bytes of a packet, from its PID to its CRC, whatever they
    /// are.
    Send(Vec<u8>),
    /// Wait for the response to the packet before, and take it.
    Receive,
}

impl Exchange {
    /// The most bit times that the step takes, with the gap before it.
    fn bits(&self, speed: Speed) -> u64 {
        let (gap, most) = match speed {
            Speed::Low | Speed::Full => (GAP, MAX_PACKET),
            Speed::High => (HIGH_SPEED_GAP, HIGH_SPEED_MAX_DATA),
        };
        let bytes = match self {
            Exchange::Send(bytes) => bytes.len().saturating_sub(1),
            Exchange::Receive => 2 + most,
        };
        gap + packet_bits(speed, 8 * bytes as u64)
    }
}

enum Request {
    Reset,
    Suspend,
    Resume,
    Setup(Endpoint, [u8; 8]),
    Out(Endpoint, Vec<u8>),
    In(Endpoint),
    IsochronousOut(Endpoint, Vec<u8>),
    IsochronousIn(Endpoint),
    Exchange(Vec<Exchange>),
}

/// What a request is, as the host's task tells requests apart.
#[derive(Clone, Copy)]
enum Kind {
    Reset,
    Suspend,
    Resume,
    /// A transaction, or an exchange, that takes at most this many bit
    /// times on the bus.
    Transaction(u64),
}

impl Request {
    fn kind(&self, speed: Speed) -> Kind {
        // At high speed the data of an isochronous endpoint may be that of
        // several transactions, and an OUT may have a PING before it.
        let isochronous = |endpoint: &Endpoint| {
            let data = transaction_bits(speed, endpoint.max_packet);
            Kind::Transaction(data * u64::from(endpoint.transactions))
        };
        match self {
            Request::Reset => Kind::Reset,
            Request::Suspend => Kind::Suspend,
            Request::Resume => Kind::Resume,
            Request::Setup(_, request) => Kind::Transaction(transaction_bits(speed, request.len())),
            Request::Out(endpoint, data) => {
                let ping = if endpoint.needs_ping { transaction_bits(speed, 0) } else { 0 };
                Kind::Transaction(ping + transaction_bits(speed, data.len()))
            }
            Request::IsochronousOut(endpoint, _) if speed == Speed::High => isochronous(endpoint),
            Request::IsochronousOut(_, data) => {
                Kind::Transaction(transaction_bits(speed, data.len()))
            }
            Request::IsochronousIn(endpoint) => isochronous(endpoint),
            Request::In(endpoint) => {
                Kind::Transaction(transaction_bits(speed, endpoint.max_packet))
            }
            Request::Exchange(steps) => {
                Kind::Transaction(steps.iter().map(|step| step.bits(speed)).sum())
            }
        }
    }
}

enum Answer {
    Reset,
    Suspended,
    Resumed,
    Sent(Endpoint, Result<(), Failure>),
    Received(Endpoint, Result<Vec<u8>, Failure>),
    Exchanged(Vec<Option<Result<Packet, PacketError>>>),
}

impl Host {
    /// Connect a host to a bus with a full-speed device. `by` names it in
    /// findings. It does nothing until a test resets the bus.
    pub fn new(sim: &mut Builder, pins: Pins, by: &'static str) -> Host {
        Host::at_speed(sim, pins, Speed::Full, by)
    }

    /// Connect a host to a bus with a low-speed device. Otherwise as
    /// [`Host::new`].
    pub fn low_speed(sim: &mut Builder, pins: Pins, by: &'static str) -> Host {
        Host::at_speed(sim, pins, Speed::Low, by)
    }

    /// Connect a host to a bus with a device that may be capable of high speed
    /// or not, which each reset finds out. Otherwise as [`Host::new`].
    ///
    /// The levels of high speed are voltages, so the host's rails and the
    /// device's need a source, and the pull-up of the device a driver of its
    /// own.
    pub fn high_speed(sim: &mut Builder, pins: Pins, by: &'static str) -> Host {
        let connection = Connection::new(sim, pins, by).with_high_speed(sim, None);
        Host::connect(sim, connection, pins, Speed::Full)
    }

    fn at_speed(sim: &mut Builder, pins: Pins, speed: Speed, by: &'static str) -> Host {
        let connection = Connection::new(sim, pins, by).with_speed(speed);
        Host::connect(sim, connection, pins, speed)
    }

    fn connect(sim: &mut Builder, connection: Connection, pins: Pins, speed: Speed) -> Host {
        let bus = transaction::Host::connect(sim.cx(), connection);
        let shared = sim.state(Shared::default());
        let requested = sim.signal();
        let answered = sim.signal();
        sim.spawn({
            let shared = shared.clone();
            move |cx| run(cx, bus, shared, requested, answered)
        });
        Host { cx: sim.cx(), pins, speed, shared, requested, answered }
    }

    /// The speed of the bus since the last reset, which finds out whether the
    /// device is capable of high speed. It is full speed before the first one
    /// of a host for high speed.
    pub fn speed(&self) -> Speed {
        self.shared.get(|shared| shared.speed).unwrap_or(self.speed)
    }

    /// Reset the bus for 50 ms (section 7.1.7.5). Returns at the end of
    /// the reset. Frames start then, and transactions wait for the 10 ms of
    /// reset recovery.
    pub async fn reset(&mut self) {
        let Answer::Reset = self.ask(Request::Reset).await else {
            unreachable!("a reset is answered as one");
        };
    }

    /// Suspend the bus: stop sending start-of-frame packets, so that the
    /// function on it suspends once the bus has been idle for 3 ms
    /// (sections 7.1.7.6 and 7.1.7.6.1). Returns once the host has stopped,
    /// after the requests asked for before.
    ///
    /// Panics before the first reset, or if the bus is suspended.
    pub async fn suspend(&mut self) {
        let Answer::Suspended = self.ask(Request::Suspend).await else {
            unreachable!("a suspend is answered as suspended");
        };
    }

    /// Resume the suspended bus: drive K for 20 ms and end it with a
    /// low-speed EOP (section 7.1.7.7). Returns at the end of the EOP.
    /// Frames start again 1 ms later, and transactions wait for the 10 ms
    /// of resume recovery.
    ///
    /// Panics if the bus is not suspended, as when a device has woken it.
    pub async fn resume(&mut self) {
        let Answer::Resumed = self.ask(Request::Resume).await else {
            unreachable!("a resume is answered as resumed");
        };
    }

    /// Wait until the bus is no longer suspended: until the end of the
    /// host's resume signalling, whether a test or a device's remote
    /// wakeup started it. Returns at once if the bus is not suspended.
    pub async fn resumed(&mut self) {
        while self.shared.get(|shared| shared.suspended) {
            self.answered.wait().await;
        }
    }

    /// Send a SETUP transaction with `request` to `endpoint`, as
    /// [`transaction::Host::setup`] does.
    pub async fn setup(
        &mut self,
        endpoint: &mut Endpoint,
        request: [u8; 8],
    ) -> Result<(), Failure> {
        let Answer::Sent(after, result) = self.ask(Request::Setup(*endpoint, request)).await else {
            unreachable!("a SETUP is answered as sent");
        };
        *endpoint = after;
        result
    }

    /// Send an OUT transaction with `data` to `endpoint`, as
    /// [`transaction::Host::out`] does.
    ///
    /// Panics if `data` is longer than [`MAX_PACKET`], at low speed than
    /// [`LOW_SPEED_MAX_PACKET`], or at high speed than
    /// [`HIGH_SPEED_MAX_PACKET`] or the 1024 bytes of an interrupt endpoint.
    pub async fn out(&mut self, endpoint: &mut Endpoint, data: &[u8]) -> Result<(), Failure> {
        let speed = self.speed();
        let (name, most) = match speed {
            Speed::Low => ("low", LOW_SPEED_MAX_PACKET),
            Speed::Full => ("full", MAX_PACKET),
            Speed::High if endpoint.is_interrupt => ("high", HIGH_SPEED_MAX_DATA),
            Speed::High => ("high", HIGH_SPEED_MAX_PACKET),
        };
        assert!(data.len() <= most, "a {name}-speed data packet carries at most {most} bytes");
        let Answer::Sent(after, result) = self.ask(Request::Out(*endpoint, data.to_vec())).await
        else {
            unreachable!("an OUT is answered as sent");
        };
        *endpoint = after;
        result
    }

    /// Send an IN transaction to `endpoint`, as [`transaction::Host::in`]
    /// does. Bus time is kept for the endpoint's maximum packet size.
    pub async fn r#in(&mut self, endpoint: &mut Endpoint) -> Result<Vec<u8>, Failure> {
        let Answer::Received(after, result) = self.ask(Request::In(*endpoint)).await else {
            unreachable!("an IN is answered as received");
        };
        *endpoint = after;
        result
    }

    /// Send `data` to an isochronous endpoint in the next frame, or at high
    /// speed the next microframe, as
    /// [`transaction::Host::isochronous_out`] does.
    ///
    /// An isochronous endpoint has at most one transaction in a frame
    /// (section 5.6.4), so calls one after another make one in every frame.
    /// To run several endpoints at once, give each a clone of the host in a
    /// task of its own. Nothing is retried (section 5.6.5).
    ///
    /// At high speed an endpoint can have up to three transactions in a
    /// microframe, and `data` may be as long as they carry (section 5.9).
    ///
    /// Panics if `data` is longer than the endpoint's maximum packet size or
    /// than [`MAX_DATA`], at low speed, which has no isochronous transfers
    /// (section 5.6.4), or if there are no frames: before the first reset, or
    /// while the bus is suspended.
    pub async fn isochronous_out(
        &mut self,
        endpoint: &Endpoint,
        data: &[u8],
    ) -> Result<(), Failure> {
        let most = self.isochronous_most(endpoint);
        assert!(
            data.len() <= most,
            "{} bytes for an isochronous endpoint that takes {most} at once",
            data.len()
        );
        self.frame(0).await;
        let request = Request::IsochronousOut(*endpoint, data.to_vec());
        let Answer::Sent(_, result) = self.ask(request).await else {
            unreachable!("an OUT is answered as sent");
        };
        result
    }

    /// Take a packet from an isochronous endpoint in the next frame, or at high
    /// speed the data of up to three in the next microframe, as
    /// [`transaction::Host::isochronous_in`] does. Otherwise as
    /// [`Host::isochronous_out`].
    ///
    /// A packet longer than the maximum packet size is a finding.
    ///
    /// Panics if the endpoint's maximum packet size is more than
    /// [`MAX_DATA`], at low speed, or if there are no frames.
    pub async fn isochronous_in(&mut self, endpoint: &Endpoint) -> Result<Vec<u8>, Failure> {
        let most = self.isochronous_most(endpoint);
        self.frame(0).await;
        let Answer::Received(_, result) = self.ask(Request::IsochronousIn(*endpoint)).await else {
            unreachable!("an IN is answered as received");
        };
        if result.as_ref().is_ok_and(|data| data.len() > most) {
            self.report(TOO_LONG);
        }
        result
    }

    /// The most data that an isochronous endpoint moves in a (micro)frame.
    fn isochronous_most(&self, endpoint: &Endpoint) -> usize {
        let Endpoint { max_packet, transactions, .. } = *endpoint;
        let (packet, count) = match self.speed() {
            Speed::Low => panic!("low speed has no isochronous transfers"),
            Speed::Full => (MAX_DATA, 1),
            Speed::High => (HIGH_SPEED_MAX_DATA, 3),
        };
        assert!(max_packet <= packet, "an isochronous packet has at most {packet} bytes");
        assert!(
            (1..=count).contains(&transactions),
            "an isochronous endpoint has at most {count} transactions in a (micro)frame"
        );
        max_packet * usize::from(transactions)
    }

    /// Send and receive raw packets, one step after another, with nothing
    /// else on the bus in between. Returns the response that each
    /// [`Exchange::Receive`] took: `None` if there was none, and the error
    /// if it was corrupted, as [`transaction::Host::receive`] says.
    ///
    /// The steps wait, as transactions do, for reset recovery and for room
    /// before the end of the frame, kept for the longest packet that each
    /// receive might take. A packet that the host sends with an error is a
    /// finding of the function that receives it.
    ///
    /// Panics if the steps might not fit in a frame, or at high speed a
    /// microframe.
    pub async fn exchange(
        &mut self,
        steps: &[Exchange],
    ) -> Vec<Option<Result<Packet, PacketError>>> {
        let speed = self.speed();
        let bits: u64 = steps.iter().map(|step| step.bits(speed)).sum();
        let end = if speed == Speed::High { HIGH_SPEED_END_OF_FRAME } else { END_OF_FRAME };
        let room = frame_bits(speed) - sof_bits(speed) - end;
        assert!(bits <= room, "an exchange of raw USB packets fits in a frame");
        let Answer::Exchanged(responses) = self.ask(Request::Exchange(steps.to_vec())).await else {
            unreachable!("an exchange is answered as exchanged");
        };
        responses
    }

    /// Wait until `frames` frames after the start of the next frame, 0 for
    /// the next one itself: until the host sends that frame's
    /// start-of-frame packet. A transaction asked for then follows it. At high
    /// speed they are microframes.
    ///
    /// Panics if there are no frames: before the first reset, or while the
    /// bus is suspended.
    async fn frame(&mut self, frames: u64) {
        let next = self.shared.get(|shared| shared.next_frame);
        let next =
            next.expect("a USB host has frames once it has reset the bus, until it suspends it");
        self.cx.until(next + frame_length(self.speed()) * frames).await;
    }

    /// Queue a request for the host's task, and wait for its answer.
    async fn ask(&mut self, request: Request) -> Answer {
        let id = self.shared.with(|shared| {
            let id = shared.next;
            shared.next += 1;
            shared.queue.push_back((id, request));
            id
        });
        self.requested.raise();
        loop {
            let answer = self.shared.with(|shared| {
                let index = shared.answers.iter().position(|&(of, _)| of == id)?;
                Some(shared.answers.swap_remove(index).1)
            });
            if let Some(answer) = answer {
                return answer;
            }
            self.answered.wait().await;
        }
    }
}

/// The frame to come, or at high speed the microframe.
struct Frame {
    /// When its start-of-frame packet starts.
    start: Time,
    number: u16,
    /// Which of the microframes with that number it is.
    microframe: u16,
}

impl Frame {
    /// Go on to the next one at `speed`.
    fn advance(&mut self, speed: Speed) {
        self.start += frame_length(speed);
        self.microframe += 1;
        if speed != Speed::High || self.microframe == MICROFRAMES {
            self.microframe = 0;
            self.number = (self.number + 1) % FRAME_NUMBERS;
        }
    }
}

/// The host's task: send a start-of-frame packet at the start of each
/// frame, and the requests between them.
async fn run(
    cx: TaskCx,
    mut bus: transaction::Host,
    mut shared: State<Shared>,
    requested: Signal,
    answered: Signal,
) {
    // Frames start with the first reset, which enables the port.
    let mut frame: Option<Frame> = None;
    let mut suspended = false;
    // When the function has recovered from the last reset or resume.
    let mut recovered = Time::ZERO;
    loop {
        let now = cx.now();
        let speed = bus.transceiver().speed();
        if !suspended
            && let Some(frame) = &mut frame
            && now >= frame.start
        {
            start_of_frame(&cx, &mut bus, frame, &mut shared).await;
            continue;
        }
        let next =
            shared.get(|shared| shared.queue.front().map(|(_, request)| request.kind(speed)));
        match (next, &frame) {
            (None, _) if suspended => {
                if remote_wakeup(&mut bus, requested).await {
                    recovered = resume(&cx, &mut bus, &mut frame, &mut shared).await;
                    suspended = false;
                    answered.raise();
                }
            }
            (None, None) => requested.wait().await,
            (None, Some(frame)) => {
                cx.within(frame.start - now, requested.wait()).await;
            }
            (Some(Kind::Reset), _) => {
                let (id, _) = pop(&mut shared);
                let (started, recovery) = reset(&cx, &mut bus, &mut shared).await;
                (frame, recovered, suspended) = (Some(started), recovery, false);
                answer(&mut shared, answered, id, Answer::Reset);
            }
            (Some(Kind::Suspend), _) => {
                assert!(
                    frame.is_some() && !suspended,
                    "a USB host suspends only a bus that it has reset and not suspended"
                );
                let (id, _) = pop(&mut shared);
                suspended = true;
                shared.with(|shared| {
                    shared.next_frame = None;
                    shared.suspended = true;
                });
                answer(&mut shared, answered, id, Answer::Suspended);
            }
            (Some(Kind::Resume), _) => {
                assert!(suspended, "a USB host resumes only a suspended bus");
                let (id, _) = pop(&mut shared);
                // At high speed the host sees the suspend itself, and only
                // resumes after it.
                while bus.transceiver().speed() == Speed::High {
                    bus.transceiver().next_event().await;
                }
                recovered = resume(&cx, &mut bus, &mut frame, &mut shared).await;
                suspended = false;
                answer(&mut shared, answered, id, Answer::Resumed);
            }
            (Some(Kind::Transaction(_)), _) if suspended => {
                panic!("a USB host sends no transaction while the bus is suspended")
            }
            (Some(Kind::Transaction(_)), None) => {
                panic!("a USB host sends no transaction until it resets the bus")
            }
            (Some(Kind::Transaction(bits)), Some(frame)) => {
                let latest = frame.start - end_of_frame(speed) - speed.bits(bits);
                if now < recovered {
                    cx.until(recovered.min(frame.start)).await;
                } else if now > latest {
                    cx.until(frame.start).await;
                } else {
                    let (id, request) = pop(&mut shared);
                    let done = transact(&mut bus, request).await;
                    answer(&mut shared, answered, id, done);
                }
            }
        }
    }
}

/// Send the SOF that starts `frame`, and go on to the next one.
async fn start_of_frame(
    cx: &TaskCx,
    bus: &mut transaction::Host,
    frame: &mut Frame,
    shared: &mut State<Shared>,
) {
    bus.sof(frame.number).await;
    if bus.transceiver().is_disconnected() {
        cx.unmodelled("a USB disconnect");
    }
    frame.advance(bus.transceiver().speed());
    let next = frame.start;
    shared.with(|shared| shared.next_frame = Some(next));
}

/// How long before the next frame the bus has to be quiet.
fn end_of_frame(speed: Speed) -> Time {
    match speed {
        Speed::Low | Speed::Full => Speed::Full.bits(END_OF_FRAME),
        Speed::High => speed.bits(HIGH_SPEED_END_OF_FRAME),
    }
}

/// Wait on the suspended bus for a request or for a device's remote
/// wakeup, and return whether it was a wakeup.
async fn remote_wakeup(bus: &mut transaction::Host, requested: Signal) -> bool {
    type Waiting<'a> = Pin<Box<dyn Future<Output = bool> + Send + 'a>>;
    let request: Waiting = Box::pin(async move {
        requested.wait().await;
        false
    });
    let wakeup: Waiting = Box::pin(async { bus.transceiver().next_event().await == Event::Resume });
    first([request, wakeup]).await.1
}

/// Reset the bus, and start frames 1 ms after, or microframes 125 µs after,
/// from frame 0. Returns the first frame and when the function has recovered.
async fn reset(
    cx: &TaskCx,
    bus: &mut transaction::Host,
    shared: &mut State<Shared>,
) -> (Frame, Time) {
    bus.reset().await;
    let speed = bus.transceiver().speed();
    let next = cx.now() + frame_length(speed);
    shared.with(|shared| {
        shared.speed = Some(speed);
        shared.next_frame = Some(next);
        shared.suspended = false;
    });
    (Frame { start: next, number: 0, microframe: 0 }, cx.now() + RESET_RECOVERY)
}

/// Resume the suspended bus, and start frames again 1 ms after, or 125 µs at
/// high speed. Returns when the function has recovered.
async fn resume(
    cx: &TaskCx,
    bus: &mut transaction::Host,
    frame: &mut Option<Frame>,
    shared: &mut State<Shared>,
) -> Time {
    bus.resume().await;
    let next = cx.now() + frame_length(bus.transceiver().speed());
    frame.as_mut().expect("a suspended bus has been reset").start = next;
    shared.with(|shared| {
        shared.next_frame = Some(next);
        shared.suspended = false;
    });
    cx.now() + RESUME_RECOVERY
}

/// Take the oldest request off the queue.
fn pop(shared: &mut State<Shared>) -> (u64, Request) {
    shared.with(|shared| shared.queue.pop_front()).expect("a request is queued")
}

/// Give the answer to request `id`.
fn answer(shared: &mut State<Shared>, answered: Signal, id: u64, answer: Answer) {
    shared.with(|shared| shared.answers.push((id, answer)));
    answered.raise();
}

/// Run a transaction on the bus.
async fn transact(bus: &mut transaction::Host, request: Request) -> Answer {
    match request {
        Request::Reset | Request::Suspend | Request::Resume => {
            unreachable!("only transactions are transacted")
        }
        Request::Setup(mut endpoint, request) => {
            let result = bus.setup(&mut endpoint, request).await;
            Answer::Sent(endpoint, result)
        }
        Request::Out(mut endpoint, data) => {
            let result = bus.out(&mut endpoint, &data).await;
            Answer::Sent(endpoint, result)
        }
        Request::In(mut endpoint) => {
            let result = bus.r#in(&mut endpoint).await;
            Answer::Received(endpoint, result)
        }
        Request::IsochronousOut(endpoint, data) => {
            let result = bus.isochronous_out(&endpoint, &data).await;
            Answer::Sent(endpoint, result)
        }
        Request::IsochronousIn(endpoint) => {
            let result = bus.isochronous_in(&endpoint).await;
            Answer::Received(endpoint, result)
        }
        Request::Exchange(steps) => {
            let mut responses = Vec::new();
            for step in steps {
                match step {
                    Exchange::Send(bytes) => bus.bytes_send(&bytes).await,
                    Exchange::Receive => responses.push(bus.receive().await),
                }
            }
            Answer::Exchanged(responses)
        }
    }
}

/// The most bit times that a SETUP, OUT or IN transaction with `data`
/// bytes of data takes: the token, the data and the handshake, with the
/// longest gaps between them. An isochronous one takes less, as it has no
/// handshake.
const fn transaction_bits(speed: Speed, data: usize) -> u64 {
    let gap = match speed {
        Speed::Low | Speed::Full => GAP,
        Speed::High => HIGH_SPEED_GAP,
    };
    let data = data as u64;
    // A token and a handshake have 16 bits after the PID and none.
    packet_bits(speed, 16) + gap + packet_bits(speed, 16 + 8 * data) + gap + packet_bits(speed, 0)
}

/// The most bit times that a packet with `bits` bits after its PID takes:
/// SYNC and PID, those bits, a stuffed bit after every six (section
/// 7.1.9), and the EOP.
const fn packet_bits(speed: Speed, bits: u64) -> u64 {
    match speed {
        Speed::Low | Speed::Full => (16 + bits) * 7 / 6 + 1 + EOP,
        Speed::High => (8 + bits) * 7 / 6 + 1 + HIGH_SPEED_SYNC_AND_EOP,
    }
}

/// The most bit times of a start-of-frame packet, whose EOP is 32 bits longer
/// at high speed (section 7.1.13.2.2).
const fn sof_bits(speed: Speed) -> u64 {
    match speed {
        Speed::Low | Speed::Full => packet_bits(speed, 16),
        Speed::High => packet_bits(speed, 16) + 32,
    }
}
