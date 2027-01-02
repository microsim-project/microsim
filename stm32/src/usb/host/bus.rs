//! The host's side of the bus, on USB_ker_ck.

use std::future::poll_fn;
use std::pin::Pin;
use std::task::Poll;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::{HandshakePid, Packet, TokenPid};
use microsim_proto::usb::{Role, Speed, Transceiver};

use super::{Job, Next, Outcome};
use crate::full_speed::host::{self, TIMEOUT, becomes, is_gone, release, send};
use crate::full_speed::{self, Data, Phy, Response, Task, pid};
use crate::usb::bus::{act, report};
use crate::usb::endpoint::{Failure, NAK, STALL, Way};
use crate::usb::{L2RES, Regs, USBRST, Wires, memory};

type Bus = full_speed::Bus<Regs>;

/// How long a line is high before the host takes that for a device: "22
/// consecutive cycles of the USB clock (48 MHz)" (section 71.6.2).
const CONNECT: Time = Time::from_ps(22 * 1_000_000 / 48);

/// For how many bit times both lines are low before the host takes the device
/// for gone: "after SE0 state is seen for 22 bit times" (the same).
const DISCONNECT: u64 = 22;

/// Be the host, while the USB is one that has power.
pub async fn hosted(cx: Cx<Regs>, wires: Wires) {
    let phy = wires.phy;
    loop {
        becomes(cx, Regs::is_hosting).await;
        // The pull-downs act from here on.
        cx.clocks(1).await;
        let ends = becomes(cx, |regs: &Regs| !regs.is_hosting());
        let runs = async move {
            // The transceiver works after tSTARTUP.
            Context::until(&cx, cx.regs(|regs| regs.starts)).await;
            run(cx, phy).await;
        };
        let tasks: [Task; 2] = [Box::pin(ends), Box::pin(runs)];
        first(tasks).await;
        release(cx, &phy);
        act(cx, |regs, bus| regs.port_stop(bus.cycle));
    }
}

async fn run(cx: Cx<Regs>, phy: Phy) {
    loop {
        let speed = connected(cx, phy).await;
        act(cx, |regs, _| regs.port_connect(speed));
        let tasks: [Task; 2] =
            [Box::pin(disconnected(cx, phy, speed)), Box::pin(serve(cx, phy, speed))];
        first(tasks).await;
        release(cx, &phy);
        act(cx, |regs, bus| regs.port_disconnect(bus.cycle));
    }
}

fn resets(regs: &Regs) -> bool {
    regs.cntr & USBRST != 0
}

/// Wait for a device. USBRST drives the reset without one too.
async fn connected(cx: Cx<Regs>, phy: Phy) -> Speed {
    loop {
        let mut speed = None;
        {
            let hears = async {
                speed = Some(host::connected(cx, &phy, CONNECT).await);
                // The clock samples the lines.
                becomes(cx, |regs: &Regs| regs.clock.runs).await;
            };
            let any: [Pin<Box<dyn Future<Output = ()> + Send + '_>>; 2] = [
                Box::pin(becomes(cx, |regs: &Regs| resets(regs) && regs.clock.runs)),
                Box::pin(hears),
            ];
            first(any).await;
        }
        if cx.regs(|regs| resets(regs)) {
            host_check(cx);
            let mut bus = Transceiver::connect(cx, phy.connection, Role::Host);
            host::reset_send(cx, &phy, &mut bus, |regs| !resets(regs)).await;
        } else if let Some(speed) = speed
            && !is_gone(cx, &phy)
        {
            return speed;
        }
    }
}

/// Wait for the device to go.
async fn disconnected(cx: Cx<Regs>, phy: Phy, speed: Speed) {
    loop {
        host::disconnected(cx, &phy, speed.bits(DISCONNECT), resets).await;
        becomes(cx, |regs: &Regs| regs.clock.runs).await;
        if is_gone(cx, &phy) {
            return;
        }
    }
}

/// Notice what happens on the suspended bus, for which the host needs no clock:
/// a remote wakeup, or a device that comes or goes.
pub async fn wakes(cx: Cx<Regs>, wires: Wires) {
    let phy = wires.phy;
    let wakes = move || {
        let is_suspended = |regs: &mut Regs| regs.is_hosting() && regs.suspended_at.is_some();
        if !cx.regs(is_suspended) {
            return false;
        }
        let idle = match cx.regs(|regs| regs.host.speed) {
            Some(Speed::Full | Speed::High) => [true, false],
            Some(Speed::Low) => [false, true],
            None => [false, false],
        };
        phy.levels(cx).map(|level| level == Level::High) != idle
    };
    loop {
        let wakes = poll_fn(move |_| if wakes() { Poll::Ready(()) } else { Poll::Pending });
        let tasks: [Task; 2] = [Box::pin(wakes), Box::pin(async move { phy.changed(cx).await })];
        if first(tasks).await.0 == 0 {
            act(cx, |regs, _| regs.host_wake());
        }
    }
}

/// Talk to the device at `speed`. Returns if a reset finds it gone.
async fn serve(cx: Cx<Regs>, phy: Phy, speed: Speed) {
    let mut bus = Transceiver::connect(cx, phy.connection.with_speed(speed), Role::Host);
    loop {
        let written = cx.written();
        let next = act(cx, |regs, bus| regs.host_next(speed, bus));
        match next {
            Err(fault) => {
                cx.fault(fault);
                cx.clocks(1).await;
            }
            Ok(Next::Reset) => {
                host_check(cx);
                host::reset_send(cx, &phy, &mut bus, |regs| !resets(regs)).await;
                // The device's pull-up acts at once, if it is still there.
                Context::delay(&cx, speed.bits(DISCONNECT)).await;
                if is_gone(cx, &phy) {
                    return;
                }
                act(cx, |regs, bus| regs.port_enable(bus.time()));
            }
            Ok(Next::Resume) => {
                host_check(cx);
                let done = |regs: &Regs| regs.cntr & L2RES == 0;
                full_speed::resume_send(cx, &phy, &mut bus, done).await;
                act(cx, |regs, bus| regs.frames_resume(bus.time()));
            }
            Ok(Next::Frame(number)) => {
                host_check(cx);
                cx.drive(cx.regs(|regs| regs.wires.sof.1), Drive::High);
                host::frame_send(cx, &phy, &mut bus, speed, number).await;
            }
            Ok(Next::Transaction(job)) => {
                match transaction(cx, &phy, &mut bus, speed, &job).await {
                    Ok(outcome) => act(cx, |regs, bus| regs.job_end(&job, outcome, bus.time())),
                    Err(fault) => cx.fault(fault),
                }
            }
            Ok(Next::Wait(until)) => {
                // Without a write the clock comes back.
                let waits = cx.regs(|regs| !regs.clock.runs);
                let clocked = becomes(cx, move |regs: &Regs| waits && regs.clock.runs);
                host::next_wait(cx, written, until, clocked).await;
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

/// Do a transaction: a token, data one way or the other, and a handshake.
async fn transaction(
    cx: Cx<Regs>,
    phy: &Phy,
    bus: &mut Bus,
    speed: Speed,
    job: &Job,
) -> Result<Outcome, PeripheralFault> {
    let (address, endpoint) = job.channel.target();
    let token = match job.way() {
        Way::Rx => TokenPid::In,
        Way::Tx if job.channel.is_setup() => TokenPid::Setup,
        Way::Tx => TokenPid::Out,
    };
    send(cx, phy, bus, speed, &Packet::Token { pid: token, address, endpoint }).await;
    let is_isochronous = job.channel.is_isochronous();
    if let Some((pid, data)) = job.data.clone() {
        send(cx, phy, bus, speed, &Packet::Data { pid, data }).await;
        if is_isochronous {
            return Ok(Outcome::Done(None));
        }
    }
    match full_speed::response_receive(cx, phy, bus).await? {
        Response::Nothing => return Ok(Outcome::Failed(Failure::Timeout)),
        Response::Broken => {
            // Its end may not be one.
            Context::delay(&cx, speed.bits(TIMEOUT)).await;
            return Ok(Outcome::Failed(Failure::Protocol));
        }
        Response::Data(data) if token == TokenPid::In => {
            return data_take(cx, phy, bus, speed, job, data).await;
        }
        Response::Other(Packet::Handshake(pid)) if !is_isochronous => match pid {
            HandshakePid::Ack if token != TokenPid::In => return Ok(Outcome::Done(None)),
            HandshakePid::Nak if token != TokenPid::Setup => return Ok(Outcome::Refused(NAK)),
            HandshakePid::Stall if token != TokenPid::Setup => return Ok(Outcome::Refused(STALL)),
            _ => {}
        },
        Response::Data(_) | Response::Other(_) => {}
    }
    report(cx, "USB, an answer that the transaction does not allow");
    Ok(Outcome::Failed(Failure::Protocol))
}

/// Take the data that the device has sent, and acknowledge it.
async fn data_take(
    cx: Cx<Regs>,
    phy: &Phy,
    bus: &mut Bus,
    speed: Speed,
    job: &Job,
    data: Data,
) -> Result<Outcome, PeripheralFault> {
    let count = data.bytes.len();
    let is_isochronous = job.channel.is_isochronous();
    if is_isochronous {
        memory::isochronous_check(count)?;
    } else if !data.is_intact {
        return Ok(Outcome::Failed(Failure::Data));
    } else if data.pid != pid(job.channel.toggle(Way::Rx)) {
        // The device did not see the last ACK (USB 2.0 section 8.6.4).
        send(cx, phy, bus, speed, &Packet::Handshake(HandshakePid::Ack)).await;
        return Ok(Outcome::Repeated);
    }
    let fits = cx.access(|regs, bus| {
        regs.memory_follow(bus);
        regs.memory.store(job.descriptor(), &data.bytes)
    })?;
    if !fits {
        report(cx, "USB, a packet longer than the channel's buffer");
        return Ok(Outcome::Failed(Failure::Protocol));
    }
    if is_isochronous {
        return Ok(if data.is_intact {
            Outcome::Done(Some(count))
        } else {
            Outcome::Damaged(count)
        });
    }
    send(cx, phy, bus, speed, &Packet::Handshake(HandshakePid::Ack)).await;
    Ok(Outcome::Done(Some(count)))
}
