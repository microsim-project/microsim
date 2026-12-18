//! A USB host at full speed on D+ and D−, which a test drives through
//! `async` methods.
//!
//! Written from the USB 2.0 specification of 27 April 2000. The host runs
//! as a task of its own. Once it has reset the bus, it divides time into
//! frames of 1 ms and starts each with a start-of-frame packet, whatever
//! else goes on (sections 8.4.3 and 10.2.3), so that the function on the
//! bus does not suspend. The frame number counts up from 0 after each reset
//! and rolls over after 7FFh (section 8.3.3).
//!
//! The transactions that tests ask for go out in the order asked, between
//! the start-of-frame packets. A transaction waits:
//!
//! - until 10 ms after the end of a reset, the reset recovery time TRSTRCY
//!   (sections 7.1.7.5 and 9.2.6.2).
//! - until the next frame, if it might not end 42 bit times before the next
//!   start-of-frame packet. That is a more conservative rule than the
//!   prediction of section 11.3, which it allows.
//!
//! Transactions are those of [`microsim_logic::usb::transaction`]: SETUP,
//! OUT and IN, with their handshakes and data toggles. Below them, a test
//! can [exchange](Host::exchange) raw packets, malformed or out of order,
//! to make transactions of its own. On top of them, the
//! host runs control, bulk and interrupt transfers, the standard requests
//! of section 9.4, whose descriptors [`descriptor`] reads, and
//! enumeration. Attach and detach are not modelled: a disconnect faults.

use std::collections::VecDeque;

use microsim_core::sim::{Builder, Clock, Signal, State, TaskCx, Time};
use microsim_logic::usb::packet::{Packet, PacketError};
use microsim_logic::usb::transaction::{self, Endpoint, Failure, MAX_PACKET};
use microsim_logic::usb::{BIT_RATE, Pins};

mod control;
pub mod descriptor;
mod enumerate;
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

/// The frame numbers: 11 bits (section 8.3.3).
const FRAME_NUMBERS: u16 = 0x800;

/// TRSTRCY, the time after a reset in which the host leaves the function
/// to recover (section 7.1.7.5).
const RESET_RECOVERY: Time = Time::from_ms(10);

/// The bit times of a frame.
const FRAME_BITS: u64 = BIT_RATE / 1000;

/// The bit times before the next start-of-frame packet by which a
/// transaction must have ended. A host may not start a packet later than
/// bit time 42 before it, and a function's packet must end by bit time 41
/// (sections 11.3.1 and 11.3.3).
const END_OF_FRAME: u64 = 42;

/// The most bit times between two packets of a transaction: a host waits
/// 18 for a response before it gives up (section 7.1.19.1).
const GAP: u64 = 18;

/// The bit times of an EOP: two of SE0 and one of J (section 7.1.13.2).
const EOP: u64 = 3;

/// A USB host. Its methods are for use inside tasks, and each returns once
/// the host has done what it asked. Clones are handles on the same host,
/// for tasks of their own.
#[derive(Clone)]
pub struct Host {
    cx: TaskCx,
    pins: Pins,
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
    /// When the next frame starts, once the first reset has started frames.
    next_frame: Option<Time>,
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
    fn bits(&self) -> u64 {
        match self {
            Exchange::Send(bytes) => GAP + packet_bits(8 * bytes.len().saturating_sub(1) as u64),
            Exchange::Receive => GAP + packet_bits(16 + 8 * MAX_PACKET as u64),
        }
    }
}

enum Request {
    Reset,
    Setup(Endpoint, [u8; 8]),
    Out(Endpoint, Vec<u8>),
    In(Endpoint),
    Exchange(Vec<Exchange>),
}

impl Request {
    /// The most bit times that the request takes on the bus, if it is a
    /// transaction.
    fn transaction_bits(&self) -> Option<u64> {
        match self {
            Request::Reset => None,
            Request::Setup(_, request) => Some(transaction_bits(request.len())),
            Request::Out(_, data) => Some(transaction_bits(data.len())),
            Request::In(endpoint) => Some(transaction_bits(endpoint.max_packet)),
            Request::Exchange(steps) => Some(steps.iter().map(Exchange::bits).sum()),
        }
    }
}

enum Answer {
    Reset,
    Sent(Endpoint, Result<(), Failure>),
    Received(Endpoint, Result<Vec<u8>, Failure>),
    Exchanged(Vec<Option<Result<Packet, PacketError>>>),
}

impl Host {
    /// Connect a host to the bus. `by` names it in findings. It does
    /// nothing until a test resets the bus.
    pub fn new(sim: &mut Builder, pins: Pins, by: &'static str) -> Host {
        let bus = transaction::Host::new(sim, pins, by);
        let shared = sim.state(Shared::default());
        let requested = sim.signal();
        let answered = sim.signal();
        sim.spawn({
            let shared = shared.clone();
            move |cx| run(cx, bus, shared, requested, answered)
        });
        Host { cx: sim.cx(), pins, shared, requested, answered }
    }

    /// Reset the bus for 50 ms (section 7.1.7.5). Returns at the end of
    /// the reset. Frames start then, and transactions wait for the 10 ms of
    /// reset recovery.
    pub async fn reset(&mut self) {
        let Answer::Reset = self.ask(Request::Reset).await else {
            unreachable!("a reset is answered as one");
        };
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
    /// Panics if `data` is longer than [`MAX_PACKET`].
    pub async fn out(&mut self, endpoint: &mut Endpoint, data: &[u8]) -> Result<(), Failure> {
        assert!(data.len() <= MAX_PACKET, "a full-speed data packet carries at most 64 bytes");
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
    /// Panics if the steps might not fit in a frame.
    pub async fn exchange(
        &mut self,
        steps: &[Exchange],
    ) -> Vec<Option<Result<Packet, PacketError>>> {
        let bits: u64 = steps.iter().map(Exchange::bits).sum();
        let room = FRAME_BITS - packet_bits(16) - END_OF_FRAME;
        assert!(bits <= room, "an exchange of raw USB packets fits in a frame");
        let Answer::Exchanged(responses) = self.ask(Request::Exchange(steps.to_vec())).await else {
            unreachable!("an exchange is answered as exchanged");
        };
        responses
    }

    /// Wait until `frames` frames after the start of the next frame, 0 for
    /// the next one itself: until the host sends that frame's
    /// start-of-frame packet. A transaction asked for then follows it.
    ///
    /// Panics before the first reset, which starts frames.
    async fn frame(&mut self, frames: u64) {
        let next = self.shared.get(|shared| shared.next_frame);
        let next = next.expect("a USB host has frames once it has reset the bus");
        self.cx.until(next + FRAME * frames).await;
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

/// The frame to come.
struct Frame {
    /// When its start-of-frame packet starts.
    start: Time,
    number: u16,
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
    // When the function has recovered from the last reset.
    let mut recovered = Time::ZERO;
    loop {
        let now = cx.now();
        if let Some(frame) = &mut frame
            && now >= frame.start
        {
            bus.sof(frame.number).await;
            frame.start += FRAME;
            frame.number = (frame.number + 1) % FRAME_NUMBERS;
            let next = frame.start;
            shared.with(|shared| shared.next_frame = Some(next));
            continue;
        }
        let next = shared
            .get(|shared| shared.queue.front().map(|(_, request)| request.transaction_bits()));
        match (next, &frame) {
            (None, None) => requested.wait().await,
            (None, Some(frame)) => {
                cx.within(frame.start - now, requested.wait()).await;
            }
            (Some(None), _) => {
                let (id, _) = pop(&mut shared);
                bus.reset().await;
                let next = cx.now() + FRAME;
                frame = Some(Frame { start: next, number: 0 });
                shared.with(|shared| shared.next_frame = Some(next));
                recovered = cx.now() + RESET_RECOVERY;
                answer(&mut shared, answered, id, Answer::Reset);
            }
            (Some(Some(_)), None) => {
                panic!("a USB host sends no transaction until it resets the bus")
            }
            (Some(Some(bits)), Some(frame)) => {
                let latest = frame.start - bit_span(END_OF_FRAME + bits);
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
        Request::Reset => unreachable!("a reset is no transaction"),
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
        Request::Exchange(steps) => {
            let mut responses = Vec::new();
            for step in steps {
                match step {
                    Exchange::Send(bytes) => bus.send_bytes(&bytes).await,
                    Exchange::Receive => responses.push(bus.receive().await),
                }
            }
            Answer::Exchanged(responses)
        }
    }
}

/// The most bit times that a SETUP, OUT or IN transaction with `data`
/// bytes of data takes: the token, the data and the handshake, with the
/// longest gaps between them.
const fn transaction_bits(data: usize) -> u64 {
    let data = data as u64;
    // A token and a handshake have 16 bits after the PID and none.
    packet_bits(16) + GAP + packet_bits(16 + 8 * data) + GAP + packet_bits(0)
}

/// The most bit times that a packet with `bits` bits after its PID takes:
/// SYNC and PID, those bits, a stuffed bit after every six (section
/// 7.1.9), and the EOP.
const fn packet_bits(bits: u64) -> u64 {
    (16 + bits) * 7 / 6 + 1 + EOP
}

/// The span of `bits` bit times.
fn bit_span(bits: u64) -> Time {
    Clock::new(BIT_RATE).time_of_edge(bits)
}
