//! The host's side of the bus, on the 48 MHz clock.

use std::future::poll_fn;
use std::task::Poll;

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use microsim_proto::usb::{Role, Speed, Transceiver};

use super::{DATA0, DATA1, Outcome, Request, SETUP, Work};
use crate::full_speed::{self, Phy, Task, pid, waits};
use crate::otg_fs::bus::act;
use crate::otg_fs::{Regs, Wires};

type Bus = full_speed::Bus<Regs>;

/// How long a line is high before the host takes that for a device: TDCNN,
/// "at least 2.5 µs" (USB 2.0 section 7.1.7.3 and table 7-13).
const CONNECT: Time = Time::from_ns(2500);

/// How long both lines are low before the host takes the device for gone:
/// TDDIS, of 2 to 2.5 µs (the same).
const DISCONNECT: Time = Time::from_us(2);

/// How often the host looks whether firmware has read the receive FIFO.
const LOOKS: Time = Time::from_us(1);

/// The bit times between two packets, and those after which the host gives up
/// on an answer (USB 2.0 sections 7.1.18.1 and 7.1.19.1).
const GAP: u64 = 2;
const TIMEOUT: u64 = 18;

/// The time that a transaction with `bytes` bytes of data may take at most: a
/// token, the data and a handshake, each with a stuffed bit after every six,
/// and the gaps.
fn transaction_time(speed: Speed, bytes: u32) -> Time {
    let packet = |bits: u64| (16 + bits) * 7 / 6 + 4;
    let data = packet(8 * u64::from(bytes) + 16);
    speed.bits(packet(16) + data + packet(0) + 2 * TIMEOUT)
}

/// Be the host, while the OTG_FS is one that has power.
pub(in crate::otg_fs) async fn hosted(cx: Cx<Regs>, wires: Wires) {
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

/// Wait until the registers are as `are` says, whether a write has them so or
/// another task.
async fn becomes(cx: Cx<Regs>, are: fn(&Regs) -> bool) {
    poll_fn(|_| if cx.regs(|regs| are(regs)) { Poll::Ready(()) } else { Poll::Pending }).await;
}

fn release(cx: Cx<Regs>, phy: &Phy) {
    phy.connection.release(&cx);
    Cx::drive(&cx, phy.noe, Drive::High);
}

async fn run(cx: Cx<Regs>, phy: Phy) {
    loop {
        let speed = connected(cx, &phy).await;
        act(cx, |regs, _| regs.port_connect(speed));
        let tasks: [Task; 2] = [Box::pin(disconnected(cx, phy)), Box::pin(serve(cx, phy, speed))];
        first(tasks).await;
        release(cx, &phy);
        act(cx, |regs, _| regs.port_disconnect());
    }
}

/// Wait for a device, which pulls D+ up at full speed and D- at low speed.
async fn connected(cx: Cx<Regs>, phy: &Phy) -> Speed {
    loop {
        let speed = match phy.levels(cx).map(|level| level == Level::High) {
            [true, false] => Speed::Full,
            [false, true] => Speed::Low,
            _ => {
                phy.changed(cx).await;
                continue;
            }
        };
        if Context::within(&cx, CONNECT, phy.changed(cx)).await.is_none() {
            return speed;
        }
    }
}

fn is_gone(cx: Cx<Regs>, phy: &Phy) -> bool {
    phy.levels(cx).iter().all(|&level| level != Level::High)
}

/// Wait for the device to go, but for while the host resets the bus.
async fn disconnected(cx: Cx<Regs>, phy: Phy) {
    loop {
        let resets = cx.regs(|regs| regs.host.port.resets);
        if resets || !is_gone(cx, &phy) {
            phy.changed(cx).await;
        } else if Context::within(&cx, DISCONNECT, phy.changed(cx)).await.is_none() {
            return;
        }
    }
}

/// Take a remote wakeup, K on the suspended bus, for which the host needs no
/// clock.
pub(in crate::otg_fs) async fn wakes(cx: Cx<Regs>, phy: Phy) {
    let wakes = move || {
        let port = cx.regs(|regs| regs.host.port);
        let k = match port.speed {
            Some(Speed::Full) => [Level::Low, Level::High],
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
    let mut bus = Transceiver::connect(cx, phy.connection.with_speed(speed), Role::Host);
    loop {
        let written = cx.written();
        let now = Context::now(&cx);
        match act(cx, |regs, _| regs.host_next(now, speed)) {
            Next::Reset => {
                host_check(cx);
                Cx::drive(&cx, phy.noe, Drive::Low);
                bus.reset_send_until(waits(cx, |regs| !regs.host.port.resets)).await;
                Cx::drive(&cx, phy.noe, Drive::High);
                // The device's pull-up acts at once, if it is still there.
                Context::delay(&cx, DISCONNECT).await;
                if is_gone(cx, &phy) {
                    return;
                }
                act(cx, |regs, bus| regs.port_enable(bus.time()));
            }
            Next::Resume => {
                Cx::drive(&cx, phy.noe, Drive::Low);
                bus.resume_send_until(waits(cx, |regs| !regs.host.port.resumes)).await;
                Cx::drive(&cx, phy.noe, Drive::High);
                act(cx, |regs, bus| regs.host.frames_restart(bus.time()));
            }
            Next::Frame => {
                host_check(cx);
                let frame = act(cx, |regs, _| regs.frame_start());
                match speed {
                    Speed::Full => {
                        send(cx, &phy, &mut bus, speed, &Packet::Sof { frame: frame & 0x7FF })
                            .await;
                    }
                    Speed::Low => {
                        Cx::drive(&cx, phy.noe, Drive::Low);
                        bus.keep_alive_send().await;
                        Cx::drive(&cx, phy.noe, Drive::High);
                    }
                }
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
                let waits = async {
                    match until {
                        Some(until) => Context::until(&cx, until).await,
                        None => std::future::pending().await,
                    }
                };
                // `wakes` changes this without a write.
                let resumes = becomes(cx, |regs| regs.host.port.resumes && regs.is_clocked());
                let any: [std::pin::Pin<Box<dyn Future<Output = ()> + Send + '_>>; 3] =
                    [Box::pin(written), Box::pin(waits), Box::pin(resumes)];
                first(any).await;
                // What a write changes on the pins acts from here on.
                cx.clocks(1).await;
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

/// Send a packet as soon as the bus allows, with NOE low.
async fn send(cx: Cx<Regs>, phy: &Phy, bus: &mut Bus, speed: Speed, packet: &Packet) {
    if let Some(end) = bus.last_end() {
        Context::until(&cx, end + speed.bits(GAP)).await;
    }
    Cx::drive(&cx, phy.noe, Drive::Low);
    bus.send(packet).await;
    Cx::drive(&cx, phy.noe, Drive::High);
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
