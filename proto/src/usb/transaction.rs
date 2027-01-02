//! The transactions of USB: a token, and the data and handshake packets that
//! follow it.
//!
//! Written from the USB 2.0 specification, sections 8.4.6, 8.5.2, 8.5.3,
//! 8.5.5 and 8.6. A [`Host`] starts SETUP, OUT and IN transactions on an
//! [`Endpoint`] of a function, and a [`Function`] takes the tokens sent to
//! its address and answers them as tables 8-4 to 8-6 say. Both keep the
//! data toggles, DATA0 and DATA1, that tell a retried data packet from the
//! next one (section 8.6).
//!
//! Transfers, which are made of transactions, are not this module's: a
//! control transfer is a SETUP, then INs or OUTs, then a status stage whose
//! data is DATA1, which [`Endpoint::toggle`] can be set to.
//!
//! Isochronous transactions have no handshake and no toggle: their data goes
//! as DATA0, and either end takes DATA0 and DATA1 (section 8.5.5).
//!
//! At high speed a host asks a bulk or control endpoint that had no room
//! whether it has now, with PING, before it sends the data again (section
//! 8.5.1). An endpoint that takes data and has no room for more says so with
//! NYET. An isochronous endpoint can have up to three transactions in a
//! microframe, whose PIDs say how many there are (section 5.9.2).
//!
//! A response that the transaction does not allow, such as an ACK to an IN
//! token or a NAK from the host, is a
//! [`Protocol`](microsim_core::FindingKind::Protocol) finding.
//!
//! A function answers nothing until the host has reset it, and a reset
//! takes it back to the default address, 0 (sections 9.1.1.3 and 9.1.1.4).

use microsim_core::Finding;
use microsim_core::sim::{Builder, TaskCx, Time};

use super::packet::{DataPid, HandshakePid, Packet, PacketError, TokenPid};
use super::{Connection, Event, HIGH_SPEED_TIMEOUT, INTER_PACKET, Pins, Role, Speed, Transceiver};
use crate::Context;

#[cfg(test)]
mod tests;

/// The bit times after the end of a packet that a host waits for a
/// response before it starts a new transaction (section 7.1.19.1).
const HOST_TIMEOUT: u64 = 18;

/// The bit times after a corrupted packet in which a host looks for more of
/// it, in case a false EOP cut it short (section 8.7.3).
const FALSE_EOP: u64 = 16;

/// TDRSTR, the least time that a host resets a device on one of its own
/// ports for (section 7.1.7.5, table 7-13).
const ROOT_RESET: Time = Time::from_ms(50);

/// TDRSMDN, the least time that a host drives resume signalling for
/// (section 7.1.7.7, table 7-13).
const ROOT_RESUME: Time = Time::from_ms(20);

/// How long the host leaves the bus idle after a resume to high speed, so that
/// the device sees the resume end. The specification only says that the host
/// sends within 3 ms (section 7.1.7.7).
const RESUMED_IDLE: Time = Time::from_us(10);

/// The most transactions of an endpoint in a microframe (section 5.9).
const MAX_TRANSACTIONS: u8 = 3;

/// The most data that a packet carries outside isochronous transfers at
/// full speed (sections 5.5.3, 5.7.3 and 5.8.3).
pub const MAX_PACKET: usize = 64;

/// The most data that a packet carries at low speed (sections 5.5.3 and 5.7.3).
pub const LOW_SPEED_MAX_PACKET: usize = 8;

const UNEXPECTED: &str = "USB, a response that the transaction does not allow";

/// An endpoint of a function as the host sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    pub address: u8,
    pub number: u8,
    /// The data toggle that its next data packet has.
    pub toggle: DataPid,
    /// The most data that a packet of it carries.
    pub max_packet: usize,
    /// How many transactions it can have in a microframe, from 1 to 3. It is 1
    /// but for the isochronous and interrupt endpoints of high bandwidth, at
    /// high speed (section 5.9).
    pub transactions: u8,
    /// Whether it is an interrupt endpoint, which has no PING (section 8.5.1).
    pub is_interrupt: bool,
    /// Whether the endpoint had no room for more at the last OUT, so that the
    /// next one starts with a PING. Only at high speed.
    pub needs_ping: bool,
}

impl Endpoint {
    /// Endpoint `number` of the function at `address`, its toggle DATA0
    /// as after a configuration event (section 8.5.2). Its maximum packet
    /// size is [`MAX_PACKET`] until set to the one that the endpoint's
    /// descriptor gives.
    pub fn new(address: u8, number: u8) -> Endpoint {
        Endpoint {
            address,
            number,
            toggle: DataPid::Data0,
            max_packet: MAX_PACKET,
            transactions: 1,
            is_interrupt: false,
            needs_ping: false,
        }
    }
}

/// Why a transaction did not move data.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Failure {
    /// The function cannot take or give data yet.
    Nak,
    /// The endpoint is halted, or a control request is not supported.
    Stall,
    /// No response started in time (section 7.1.19.1).
    Timeout,
    /// The response had an error, and was ignored.
    Corrupted(PacketError),
    /// The data of an IN had the toggle of data already taken: the
    /// function sent it again as it did not see the last ACK. The host
    /// acknowledged it and dropped it (section 8.6.4).
    Repeated,
    /// A response that the transaction does not allow, which is a finding.
    Unexpected(Packet),
}

/// The host's end of the bus, which starts every transaction.
pub struct Host {
    cx: TaskCx,
    transceiver: Transceiver,
    /// The earliest that the next token may start.
    quiet_until: Time,
}

impl Host {
    /// Connect a host to a bus at full speed. `by` names it in findings.
    pub fn new(sim: &mut Builder, pins: Pins, by: &'static str) -> Host {
        let connection = Connection::new(sim, pins, by);
        Host::connect(sim.cx(), connection)
    }

    /// Connect a host to the bus, at the speed of `connection`, from the task
    /// that `cx` is the context of.
    pub fn connect(cx: TaskCx, connection: Connection) -> Host {
        let transceiver = Transceiver::connect(cx, connection, Role::Host);
        Host { cx, transceiver, quiet_until: Time::ZERO }
    }

    /// The host's transceiver, to send and receive packets of its own.
    pub fn transceiver(&mut self) -> &mut Transceiver {
        &mut self.transceiver
    }

    /// Reset the function on the bus: drive SE0 for 50 ms, as a host does
    /// on its own ports (section 7.1.7.5). Returns at the end of the reset.
    ///
    /// The 10 ms of recovery that the host then gives the function before
    /// it sets its address (TRSTRCY), and the start-of-frame packets that
    /// keep it from suspending meanwhile, are the caller's.
    ///
    /// Like a packet, the reset waits two bit times after the end of the
    /// last packet, whose J lasts a bit time beyond it (section 7.1.18.1).
    ///
    /// The bus is at high speed afterwards if the host's connection and the
    /// function are both capable of it, as [`Transceiver::speed`] says.
    pub async fn reset(&mut self) {
        self.quiet().await;
        self.cx.until(self.transceiver.next_start()).await;
        self.transceiver.reset_send(ROOT_RESET).await;
        self.quiet_until = self.cx.now() + self.speed().bits(INTER_PACKET);
    }

    /// Resume the suspended bus: drive K for 20 ms (TDRSMDN) and end it
    /// with a low-speed EOP (section 7.1.7.7). Returns at the end of the
    /// EOP. A host does so too once a device has started remote wakeup,
    /// taking it over.
    ///
    /// The start-of-frame packets that must follow within 3 ms, and the
    /// 10 ms of recovery that the host then gives the function (TRSMRCY),
    /// are the caller's.
    pub async fn resume(&mut self) {
        self.quiet().await;
        self.transceiver.resume_send(ROOT_RESUME).await;
        if self.speed() == Speed::High {
            self.quiet_until = self.cx.now() + RESUMED_IDLE;
        }
    }

    /// Start frame `frame`: send a start-of-frame packet, or at low speed a
    /// keep-alive, which has no number (section 11.8.4.1).
    pub async fn sof(&mut self, frame: u16) {
        self.quiet().await;
        match self.speed() {
            Speed::Full | Speed::High => self.transceiver.send_next(&Packet::Sof { frame }).await,
            Speed::Low => self.transceiver.keep_alive_send().await,
        }
    }

    /// Send a SETUP transaction: the token, then the request as DATA0
    /// (section 8.5.3). The function must take it and answer ACK, which
    /// sets the toggle to DATA1 (section 8.6.1).
    ///
    /// A NAK or STALL is a finding, as a function may not answer a SETUP
    /// so (section 8.4.6.4).
    pub async fn setup(
        &mut self,
        endpoint: &mut Endpoint,
        request: [u8; 8],
    ) -> Result<(), Failure> {
        self.token(TokenPid::Setup, endpoint).await;
        let data = Packet::Data { pid: DataPid::Data0, data: request.to_vec() };
        self.transceiver.send_next(&data).await;
        match self.response().await? {
            Packet::Handshake(HandshakePid::Ack) => {
                endpoint.toggle = DataPid::Data1;
                endpoint.needs_ping = false;
                Ok(())
            }
            other @ Packet::Handshake(HandshakePid::Nak | HandshakePid::Stall) => {
                Err(self.unexpected(other, "USB, a NAK or STALL in answer to a SETUP"))
            }
            other => Err(self.unexpected(other, UNEXPECTED)),
        }
    }

    /// Send an OUT transaction: the token, then `data` with the endpoint's
    /// toggle. An ACK flips the toggle (section 8.6.2).
    ///
    /// At high speed a NYET does too. After that, a NAK or no response, the
    /// next OUT to a bulk or control endpoint starts with a PING, and sends
    /// nothing if the function answers it with NAK or STALL (section 8.5.1).
    pub async fn out(&mut self, endpoint: &mut Endpoint, data: &[u8]) -> Result<(), Failure> {
        if endpoint.needs_ping {
            self.ping(endpoint).await?;
        }
        self.token(TokenPid::Out, endpoint).await;
        let data = Packet::Data { pid: endpoint.toggle, data: data.to_vec() };
        self.transceiver.send_next(&data).await;
        let has_ping = self.speed() == Speed::High && !endpoint.is_interrupt;
        let response = self.response().await;
        let is_ack = matches!(response, Ok(Packet::Handshake(HandshakePid::Ack)));
        endpoint.needs_ping = has_ping && !is_ack;
        match response? {
            Packet::Handshake(HandshakePid::Ack) => {
                endpoint.toggle = endpoint.toggle.other();
                Ok(())
            }
            Packet::Handshake(HandshakePid::Nyet) if has_ping => {
                endpoint.toggle = endpoint.toggle.other();
                Ok(())
            }
            other => Err(self.refused(other)),
        }
    }

    /// Ask the endpoint whether it has room for a packet, which ends the need
    /// to ask if it does (section 8.5.1).
    async fn ping(&mut self, endpoint: &mut Endpoint) -> Result<(), Failure> {
        self.token(TokenPid::Ping, endpoint).await;
        match self.response().await? {
            Packet::Handshake(HandshakePid::Ack) => {
                endpoint.needs_ping = false;
                Ok(())
            }
            other => Err(self.refused(other)),
        }
    }

    /// Send an IN transaction: the token, then take the function's data
    /// and acknowledge it (section 8.4.6.2). Data with the endpoint's
    /// toggle flips it, and data with the other is
    /// [`Failure::Repeated`] (section 8.6).
    pub async fn r#in(&mut self, endpoint: &mut Endpoint) -> Result<Vec<u8>, Failure> {
        self.token(TokenPid::In, endpoint).await;
        match self.response().await? {
            Packet::Data { pid, data } => {
                self.transceiver.send_next(&Packet::Handshake(HandshakePid::Ack)).await;
                if pid != endpoint.toggle {
                    return Err(Failure::Repeated);
                }
                endpoint.toggle = endpoint.toggle.other();
                Ok(data)
            }
            other => Err(self.refused(other)),
        }
    }

    /// Send an isochronous OUT transaction: the token, then `data` as DATA0
    /// (section 8.5.5).
    ///
    /// The function does not answer. The host listens for as long as it waits
    /// for a response, and one is a finding, such as that of an endpoint set
    /// up for bulk transfers.
    ///
    /// At high speed `data` is that of a microframe, and goes in as many
    /// transactions as its length needs. Their PIDs are those of figure 5-12.
    ///
    /// # Panics
    ///
    /// If `data` needs more transactions than the endpoint can have.
    pub async fn isochronous_out(
        &mut self,
        endpoint: &Endpoint,
        data: &[u8],
    ) -> Result<(), Failure> {
        let max_packet = match self.speed() {
            Speed::High => endpoint.max_packet,
            Speed::Low | Speed::Full => data.len().max(1),
        };
        let count = data.len().div_ceil(max_packet).max(1);
        assert!(
            count <= usize::from(endpoint.transactions),
            "{} bytes need {count} transactions of an endpoint with {}",
            data.len(),
            endpoint.transactions,
        );
        for n in 0..count {
            let part = &data[n * max_packet..data.len().min((n + 1) * max_packet)];
            let pid = match (n + 1 == count, count) {
                (true, 1) => DataPid::Data0,
                (true, 2) => DataPid::Data1,
                (true, _) => DataPid::Data2,
                (false, _) => DataPid::MData,
            };
            self.token(TokenPid::Out, endpoint).await;
            self.transceiver.send_next(&Packet::Data { pid, data: part.to_vec() }).await;
            match self.response().await {
                Err(Failure::Timeout) => {}
                Ok(other) => return Err(self.unexpected(other, UNEXPECTED)),
                Err(failure) => return Err(failure),
            }
        }
        Ok(())
    }

    /// Send an isochronous IN transaction: the token, then take the
    /// function's data, whether DATA0 or DATA1, without a handshake (section
    /// 8.5.5).
    ///
    /// At high speed the PID of the data says how many more transactions the
    /// function needs in the microframe, as in figure 5-11. This sends them,
    /// and returns their data as one. More than the endpoint can have are a
    /// finding, as is a PID that does not follow the last.
    pub async fn isochronous_in(&mut self, endpoint: &Endpoint) -> Result<Vec<u8>, Failure> {
        let mut all = Vec::new();
        let mut before = None;
        loop {
            self.token(TokenPid::In, endpoint).await;
            let (pid, data) = match self.response().await? {
                Packet::Data { pid, data } if pid != DataPid::MData => (pid, data),
                other => return Err(self.unexpected(other, UNEXPECTED)),
            };
            all.extend_from_slice(&data);
            if self.speed() != Speed::High {
                return Ok(all);
            }
            let more = match pid {
                DataPid::Data0 => 0,
                DataPid::Data1 => 1,
                DataPid::Data2 | DataPid::MData => 2,
            };
            let by = match before {
                None if more >= endpoint.transactions => {
                    Some("USB, more isochronous transactions in a microframe than the endpoint has")
                }
                Some(before) if more + 1 != before => {
                    Some("USB, the sequence of isochronous data PIDs in a microframe")
                }
                _ => None,
            };
            if let Some(by) = by {
                return Err(self.unexpected(Packet::Data { pid, data }, by));
            }
            if more == 0 {
                return Ok(all);
            }
            before = Some(more);
        }
    }

    /// Send the bytes of a packet, from its PID to its CRC, whatever they
    /// are, as soon as the bus allows: once the wait that the last
    /// response left has passed, and as long after the end of the last packet
    /// as [`Transceiver::next_start`] says. Returns at the end of its EOP.
    ///
    /// This and [`Host::receive`] make up transactions that the methods
    /// above do not, such as malformed or out-of-order ones.
    pub async fn bytes_send(&mut self, bytes: &[u8]) {
        self.quiet().await;
        self.cx.until(self.transceiver.next_start()).await;
        self.transceiver.bytes_send(bytes).await;
    }

    /// Wait for the response to the packet just sent or received, and take
    /// it, as [`Transceiver::response_receive`] does.
    ///
    /// After none, the next packet waits until 18 bit times after the end
    /// of the one before (section 7.1.19.1). After a corrupted one, it
    /// waits 16 bit times, for the rest of a packet that a false EOP cut
    /// short (section 8.7.3). At high speed it waits 736 bit times after none
    /// (section 7.1.19.2), and no longer than usual after a corrupted one.
    ///
    /// # Panics
    ///
    /// If the host has sent or received no packet since the last reset.
    pub async fn receive(&mut self) -> Option<Result<Packet, PacketError>> {
        let response = self.transceiver.response_receive().await;
        let end = self.transceiver.last_end().expect("a packet was sent");
        let speed = self.speed();
        let (timeout, false_eop) = match speed {
            Speed::High => (HIGH_SPEED_TIMEOUT, 0),
            Speed::Low | Speed::Full => (HOST_TIMEOUT, FALSE_EOP),
        };
        match response {
            None => self.quiet_until = end + speed.bits(timeout),
            Some(Err(_)) => self.quiet_until = end + speed.bits(false_eop),
            Some(Ok(_)) => {}
        }
        response
    }

    fn speed(&self) -> Speed {
        self.transceiver.speed()
    }

    async fn quiet(&mut self) {
        self.cx.until(self.quiet_until).await;
    }

    async fn token(&mut self, pid: TokenPid, endpoint: &Endpoint) {
        self.quiet().await;
        let token = Packet::Token { pid, address: endpoint.address, endpoint: endpoint.number };
        self.transceiver.send_next(&token).await;
    }

    /// The response to the packet just sent, as [`Host::receive`] takes
    /// it.
    async fn response(&mut self) -> Result<Packet, Failure> {
        match self.receive().await {
            None => Err(Failure::Timeout),
            Some(Err(error)) => Err(Failure::Corrupted(error)),
            Some(Ok(packet)) => Ok(packet),
        }
    }

    /// Why a function did not take or give data: what it answered instead.
    fn refused(&self, response: Packet) -> Failure {
        match response {
            Packet::Handshake(HandshakePid::Nak) => Failure::Nak,
            Packet::Handshake(HandshakePid::Stall) => Failure::Stall,
            other => self.unexpected(other, UNEXPECTED),
        }
    }

    fn unexpected(&self, packet: Packet, by: &'static str) -> Failure {
        let dp = self.transceiver.pins.dp;
        self.cx.report(Finding::protocol(dp, self.cx.now(), by));
        Failure::Unexpected(packet)
    }
}

/// Which way data goes, as the host sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// To the function.
    Out,
    /// To the host.
    In,
}

/// How a function answers an OUT, or the PING before one (sections 8.4.6.3 and
/// 8.5.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutReply {
    /// Take the data and answer ACK.
    Accept,
    /// Take the data and answer NYET, as there is no room for more yet. Only
    /// for bulk and control endpoints at high speed.
    Last,
    /// Answer NAK, as there is no room for the data yet.
    Nak,
    /// Answer STALL, as the endpoint is halted.
    Stall,
}

/// How a function answers an IN (section 8.4.6.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum InReply {
    /// Send this data.
    Data(Vec<u8>),
    /// Answer NAK, as there is no data yet.
    Nak,
    /// Answer STALL, as the endpoint is halted.
    Stall,
}

/// The bus reset a function, while it waited for a token.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reset;

/// A function's end of the bus, which answers the host's transactions, from
/// inside a task or the peripheral that `C` is the context of.
pub struct Function<C = TaskCx> {
    cx: C,
    transceiver: Transceiver<C>,
    /// Whether the host has reset the function since it was powered, so
    /// that it answers transactions (section 9.1.1.3).
    reset: bool,
    address: u8,
    /// The toggle of each endpoint, for data the function takes and for
    /// data it sends.
    toggles: [[DataPid; 16]; 2],
}

impl Function {
    /// Connect a function to the bus, powered but not yet reset, at the
    /// default address, 0, with every toggle DATA0. `by` names it in
    /// findings.
    pub fn new(sim: &mut Builder, pins: Pins, by: &'static str) -> Function {
        let connection = Connection::new(sim, pins, by);
        Function::connect(sim.cx(), connection)
    }
}

impl<C: Context> Function<C> {
    /// Connect a function to the bus as [`Function::new`] does, from the task
    /// or peripheral that `cx` is the context of.
    pub fn connect(cx: C, connection: Connection) -> Function<C> {
        Function {
            cx,
            transceiver: Transceiver::connect(cx, connection, Role::Device),
            reset: false,
            address: 0,
            toggles: [[DataPid::Data0; 16]; 2],
        }
    }

    /// The function's transceiver, to send and receive packets of its own.
    pub fn transceiver(&mut self) -> &mut Transceiver<C> {
        &mut self.transceiver
    }

    pub fn address(&self) -> u8 {
        self.address
    }

    /// Take tokens sent to `address` from now on (section 8.3.2.1).
    pub fn address_set(&mut self, address: u8) {
        self.address = address;
    }

    /// The toggle of the next data packet of `endpoint` in `direction`.
    pub fn toggle(&self, endpoint: u8, direction: Direction) -> DataPid {
        self.toggles[direction as usize][usize::from(endpoint)]
    }

    /// Set a toggle, as a configuration event sets it to DATA0 (section
    /// 8.5.2).
    pub fn toggle_set(&mut self, endpoint: u8, direction: Direction, toggle: DataPid) {
        self.toggles[direction as usize][usize::from(endpoint)] = toggle;
    }

    /// Wait for a token sent to the function's address, and return its PID
    /// and endpoint. Other packets are ignored (section 8.3.2), and so is
    /// every token until the host has reset the function (section
    /// 9.1.1.3).
    ///
    /// Returns [`Reset`] as soon as a reset starts, with the function back
    /// at the default address, 0 (section 9.1.1.4). A function whose connection
    /// is capable of high speed first finds out whether the host is too, as
    /// [`Transceiver::chirp`] does. Suspends and resumes
    /// are passed over.
    pub async fn token(&mut self) -> Result<(TokenPid, u8), Reset> {
        loop {
            match self.transceiver.next_event().await {
                Event::Reset => {
                    self.reset = true;
                    self.address = 0;
                    self.transceiver.chirp().await;
                    return Err(Reset);
                }
                Event::Packet(Ok(Packet::Token { pid, address, endpoint }))
                    if self.reset && address == self.address =>
                {
                    return Ok((pid, endpoint));
                }
                Event::Packet(_) | Event::Suspend | Event::Resume => {}
            }
        }
    }

    /// Take the request of a SETUP to `endpoint` and answer ACK, which sets
    /// both of its toggles to DATA1 (sections 8.4.6.4 and 8.6.1). Returns
    /// `None`, without a handshake, if no data packet came in time or it
    /// had an error.
    ///
    /// Data that is not DATA0 (section 8.5.3) or not eight bytes (section
    /// 9.3) is a finding, and taken all the same.
    pub async fn setup(&mut self, endpoint: u8) -> Option<Vec<u8>> {
        let Some(Ok(Packet::Data { pid, data })) = self.transceiver.response_receive().await else {
            return None;
        };
        if pid != DataPid::Data0 {
            self.report("USB, SETUP data that is not DATA0");
        }
        if data.len() != 8 {
            self.report("USB, SETUP data that is not eight bytes");
        }
        self.toggle_set(endpoint, Direction::Out, DataPid::Data1);
        self.toggle_set(endpoint, Direction::In, DataPid::Data1);
        self.handshake(HandshakePid::Ack).await;
        Some(data)
    }

    /// Take the data of an OUT to `endpoint` and answer it as table 8-6
    /// says: STALL if halted, ACK without taking it if its toggle is not
    /// the endpoint's, then NAK or ACK as `reply` says. Returns the data
    /// if taken, which flips the toggle (section 8.6.2).
    ///
    /// At high speed a bulk or control endpoint without room answers NYET to
    /// data whose toggle is not its own, as figure 8-29 says.
    ///
    /// # Panics
    ///
    /// If `reply` is [`OutReply::Last`] and the bus is not at high speed.
    ///
    /// Returns `None`, without a handshake, if no data packet came in time
    /// or it had an error.
    pub async fn out(&mut self, endpoint: u8, reply: OutReply) -> Option<Vec<u8>> {
        let Some(Ok(Packet::Data { pid, data })) = self.transceiver.response_receive().await else {
            return None;
        };
        let toggle = self.toggle(endpoint, Direction::Out);
        let is_high_speed = self.transceiver.speed() == Speed::High;
        assert!(is_high_speed || reply != OutReply::Last, "NYET is only at high speed");
        let (handshake, taken) = match reply {
            OutReply::Stall => (HandshakePid::Stall, None),
            OutReply::Nak | OutReply::Last if is_high_speed && pid != toggle => {
                (HandshakePid::Nyet, None)
            }
            _ if pid != toggle => (HandshakePid::Ack, None),
            OutReply::Nak => (HandshakePid::Nak, None),
            OutReply::Accept => (HandshakePid::Ack, Some(data)),
            OutReply::Last => (HandshakePid::Nyet, Some(data)),
        };
        if taken.is_some() {
            self.toggle_set(endpoint, Direction::Out, toggle.other());
        }
        self.handshake(handshake).await;
        taken
    }

    /// Answer a PING: ACK if `reply` takes the data of the OUT that follows, or
    /// else NAK or STALL (section 8.5.1, figure 8-28).
    pub async fn ping(&mut self, reply: OutReply) {
        let handshake = match reply {
            OutReply::Accept | OutReply::Last => HandshakePid::Ack,
            OutReply::Nak => HandshakePid::Nak,
            OutReply::Stall => HandshakePid::Stall,
        };
        self.handshake(handshake).await;
    }

    /// Answer an IN to `endpoint` as `reply` says (table 8-4). Data goes
    /// with the endpoint's toggle, and the host's ACK flips it (section
    /// 8.6.2). Returns whether the host acknowledged data.
    ///
    /// A handshake from the host other than ACK is a finding, as the host
    /// sends no other (section 8.4.5).
    pub async fn r#in(&mut self, endpoint: u8, reply: InReply) -> bool {
        let data = match reply {
            InReply::Data(data) => data,
            InReply::Nak => {
                self.handshake(HandshakePid::Nak).await;
                return false;
            }
            InReply::Stall => {
                self.handshake(HandshakePid::Stall).await;
                return false;
            }
        };
        let toggle = self.toggle(endpoint, Direction::In);
        self.transceiver.send_next(&Packet::Data { pid: toggle, data }).await;
        match self.transceiver.response_receive().await {
            Some(Ok(Packet::Handshake(HandshakePid::Ack))) => {
                self.toggle_set(endpoint, Direction::In, toggle.other());
                true
            }
            Some(Ok(Packet::Handshake(_))) => {
                self.report("USB, a handshake from the host other than ACK");
                false
            }
            _ => false,
        }
    }

    /// Take the data of an isochronous OUT, whether DATA0 or DATA1, without a
    /// handshake (section 8.5.5). Returns `None` if no data packet came in
    /// time or it had an error.
    pub async fn isochronous_out(&mut self) -> Option<Vec<u8>> {
        self.isochronous_out_part().await.map(|(_, data)| data)
    }

    /// Take the data of an isochronous OUT as [`Function::isochronous_out`]
    /// does, with its PID. At high speed that is MDATA if more follows in the
    /// microframe, and else tells of how many it is the last, as in figure
    /// 5-12.
    pub async fn isochronous_out_part(&mut self) -> Option<(DataPid, Vec<u8>)> {
        match self.transceiver.response_receive().await {
            Some(Ok(Packet::Data { pid, data })) => Some((pid, data)),
            _ => None,
        }
    }

    /// Answer an isochronous IN with `data` as DATA0, which the host does not
    /// acknowledge (section 8.5.5).
    pub async fn isochronous_in(&mut self, data: Vec<u8>) {
        self.isochronous_in_part(data, 0).await;
    }

    /// Answer an isochronous IN with `data`, and have the PID tell that `more`
    /// transactions follow in the microframe, at most two, as in figure 5-11.
    /// Only 0 is for full speed.
    ///
    /// # Panics
    ///
    /// If `more` is over two.
    pub async fn isochronous_in_part(&mut self, data: Vec<u8>, more: u8) {
        let pid = match more {
            0 => DataPid::Data0,
            1 => DataPid::Data1,
            2 => DataPid::Data2,
            _ => panic!("a microframe has up to {MAX_TRANSACTIONS} transactions of an endpoint"),
        };
        self.transceiver.send_next(&Packet::Data { pid, data }).await;
    }

    async fn handshake(&mut self, pid: HandshakePid) {
        self.transceiver.send_next(&Packet::Handshake(pid)).await;
    }

    fn report(&self, by: &'static str) {
        let dp = self.transceiver.pins.dp;
        self.cx.report(Finding::protocol(dp, self.cx.now(), by));
    }
}
