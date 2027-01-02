//! The host's side of the bus, on the 48 MHz clock.

use std::future::poll_fn;
use std::task::Poll;

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use microsim_proto::usb::{Role, Speed, Transceiver};

use super::{DATA0, DATA1, Outcome, Request, SETUP, Work};
use crate::full_speed::host::{self, TIMEOUT, becomes, is_gone, release, send, transaction_time};
use crate::full_speed::{self, Phy, Task, pid};
use crate::otg::bus::act;
use crate::otg::{Regs, Wires};

type Bus = full_speed::Bus<Regs>;

/// How long a line is high before the host takes that for a device: TDCNN,
/// "at least 2.5 µs" (USB 2.0 section 7.1.7.3 and table 7-13).
const CONNECT: Time = Time::from_ns(2500);

/// How long both lines are low before the host takes the device for gone:
/// TDDIS, of 2 to 2.5 µs (the same).
const DISCONNECT: Time = Time::from_us(2);

/// How often the host looks whether firmware has read the receive FIFO.
const LOOKS: Time = Time::from_us(1);

/// Be the host, while the OTG is one that has power.
pub(in crate::otg) async fn hosted(cx: Cx<Regs>, wires: Wires) {
    let phy = wires.phy;
    loop {
        becomes(cx, Regs::is_hosting).await;
        // The pull-downs act from here on.
        cx.clocks(1).await;
        let ends = becomes(cx, |regs| !regs.is_hosting());
        let tasks: [Task; 2] = [Box::pin(ends), Box::pin(run(cx, phy))];
        first(tasks).await;
        release(cx, &phy);
    }
}

async fn run(cx: Cx<Regs>, phy: Phy) {
    loop {
        let speed = host::connected(cx, &phy, CONNECT).await;
        let levels = phy.levels(cx);
        if let Err(fault) = act(cx, |regs, _| regs.port_connect(speed, levels)) {
            cx.fault(fault);
            return;
        }
        let leaves = async move {
            host::disconnected(cx, &phy, DISCONNECT, |regs: &Regs| regs.host.port.resets).await;
        };
        let tasks: [Task; 2] = [Box::pin(leaves), Box::pin(serve(cx, phy, speed))];
        first(tasks).await;
        release(cx, &phy);
        act(cx, |regs, _| regs.port_disconnect());
    }
}

/// Take a remote wakeup, K on the suspended bus, for which the host needs no
/// clock.
pub(in crate::otg) async fn wakes(cx: Cx<Regs>, phy: Phy) {
    let wakes = move || {
        let port = cx.regs(|regs| regs.host.port);
        let k = match port.speed {
            Some(Speed::Full | Speed::High) => [Level::Low, Level::High],
            Some(Speed::Low) => [Level::High, Level::Low],
            None => return false,
        };
        port.suspended && port.is_quiet && phy.levels(cx) == k
    };
    loop {
        let wakes = poll_fn(move |_| if wakes() { Poll::Ready(()) } else { Poll::Pending });
        let tasks: [Task; 2] = [Box::pin(wakes), Box::pin(async move { phy.changed(cx).await })];
        if first(tasks).await.0 == 0 {
            act(cx, |regs, _| regs.port_wake());
        }
    }
}

/// What the host does next.
enum Next {
    Reset,
    Resume,
    Frame,
    Transaction(Request),
    /// Nothing before then, if nothing changes.
    Wait(Option<Time>),
}

impl Regs {
    fn host_next(&mut self, now: Time, speed: Speed) -> Next {
        self.halts_end(now);
        if !self.is_clocked() {
            return Next::Wait(None);
        }
        let port = &mut self.host.port;
        if port.resets {
            return Next::Reset;
        }
        if port.resumes {
            return Next::Resume;
        }
        port.is_quiet = port.suspended;
        let frame = self.host.frame_due();
        if frame.is_some_and(|due| due <= now) {
            return Next::Frame;
        }
        if let Some(request) = self.request_take(now, |bytes| transaction_time(speed, bytes)) {
            return Next::Transaction(request);
        }
        let looks = self.waits_for_space().then_some(now + LOOKS);
        Next::Wait([frame, self.host.halt_due(), looks].into_iter().flatten().min())
    }
}

/// Talk to the device at `speed`. Returns if a reset finds it gone.
async fn serve(cx: Cx<Regs>, phy: Phy, speed: Speed) {
    let mut bus =
        Transceiver::connect(cx, phy.connection.without_high_speed().with_speed(speed), Role::Host);
    loop {
        let written = cx.written();
        let (now, requested) = (Context::now(&cx), cx.regs(|regs| regs.host.requested));
        match act(cx, |regs, _| regs.host_next(now, speed)) {
            Next::Reset => {
                host_check(cx);
                host::reset_send(cx, &phy, &mut bus, |regs| !regs.host.port.resets).await;
                // The device's pull-up acts at once, if it is still there.
                Context::delay(&cx, DISCONNECT).await;
                if is_gone(cx, &phy) {
                    return;
                }
                act(cx, |regs, bus| regs.port_enable(bus.time()));
            }
            Next::Resume => {
                let done = |regs: &Regs| !regs.host.port.resumes;
                full_speed::resume_send(cx, &phy, &mut bus, done).await;
                act(cx, |regs, bus| {
                    let phy_hz = regs.phy_hz();
                    regs.host.frames_restart(bus.time(), phy_hz);
                });
            }
            Next::Frame => {
                host_check(cx);
                let frame = act(cx, |regs, _| regs.frame_start());
                host::frame_send(cx, &phy, &mut bus, speed, frame & 0x7FF).await;
            }
            Next::Transaction(request) => {
                let outcome = transaction(cx, &phy, &mut bus, speed, request).await;
                act(cx, |regs, bus| {
                    regs.request_end(outcome);
                    if regs.host.frame_due().is_some_and(|end| bus.time() > end) {
                        regs.port_babble();
                    }
                });
            }
            Next::Wait(until) => {
                // `wakes` and the DMA change these without a write.
                let goes_on = becomes(cx, |regs: &Regs| {
                    let resumes = regs.host.port.resumes && regs.is_clocked();
                    resumes || regs.host.requested != requested
                });
                host::next_wait(cx, written, until, goes_on).await;
            }
        }
    }
}

/// Check what the host needs to send.
fn host_check(cx: Cx<Regs>) {
    if let Err(fault) = cx.access(|regs, bus| regs.host_check(bus)) {
        cx.fault(fault);
    }
}

/// Do what a request asks for: a token, data one way or the other, and a
/// handshake.
async fn transaction(
    cx: Cx<Regs>,
    phy: &Phy,
    bus: &mut Bus,
    speed: Speed,
    request: Request,
) -> Outcome {
    let channel = cx.regs(|regs| regs.host.channels[request.channel]);
    let (address, endpoint) = channel.target();
    let token = match &request.work {
        Work::In => TokenPid::In,
        Work::Out(_) if channel.pid == SETUP => TokenPid::Setup,
        _ => TokenPid::Out,
    };
    send(cx, phy, bus, speed, &Packet::Token { pid: token, address, endpoint }).await;
    let is_out = token != TokenPid::In;
    if let Work::Out(data) = request.work {
        let pid = pid(channel.pid == DATA1);
        send(cx, phy, bus, speed, &Packet::Data { pid, data }).await;
        if channel.is_isochronous() {
            return Outcome::Sent { is_acknowledged: false };
        }
    }
    match bus.response_receive().await {
        None => Outcome::Failed,
        Some(Err(_)) => {
            // Its end may not be one.
            Context::delay(&cx, speed.bits(TIMEOUT)).await;
            Outcome::Failed
        }
        Some(Ok(Packet::Handshake(HandshakePid::Ack))) if is_out => {
            Outcome::Sent { is_acknowledged: true }
        }
        Some(Ok(Packet::Handshake(HandshakePid::Nak))) if !channel.is_isochronous() => Outcome::Nak,
        Some(Ok(Packet::Handshake(HandshakePid::Stall))) if token != TokenPid::Setup => {
            Outcome::Stall
        }
        Some(Ok(Packet::Data { pid, data })) if !is_out => {
            if data.len() as u32 > channel.most() {
                full_speed::report(cx, phy, "USB, a packet longer than the endpoint's maximum");
                return Outcome::Babble;
            }
            if !channel.is_isochronous() {
                let ack = Packet::Handshake(HandshakePid::Ack);
                send(cx, phy, bus, speed, &ack).await;
            }
            Outcome::Received { pid: if pid == DataPid::Data1 { DATA1 } else { DATA0 }, data }
        }
        Some(Ok(_)) => {
            full_speed::report(cx, phy, "USB, an answer that the transaction does not allow");
            Outcome::Failed
        }
    }
}
