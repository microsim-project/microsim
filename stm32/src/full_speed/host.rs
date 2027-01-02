//! What the hosts of the two have in common: devices that come and go, and what
//! a host sends.

use std::future::poll_fn;
use std::pin::Pin;
use std::task::Poll;

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{Time, first};
use microsim_proto::Context;
use microsim_proto::usb::Speed;
use microsim_proto::usb::packet::Packet;

use super::{Bus, Phy, waits};

/// The pull-downs on D+ and D- of a host, RPD: USB 2.0 section 7.1.5 has 15
/// kilohms, 5% either way. DS14216 rev 5 and DS13086 rev 10 have no value of
/// their own.
pub const PULL_DOWN: Electrical = Electrical { pull_down: 15_000.0, ..Electrical::PLACEHOLDER };

/// The bit times between two packets, and those after which the host gives up
/// on an answer (USB 2.0 sections 7.1.18.1 and 7.1.19.1).
const GAP: u64 = 2;
pub const TIMEOUT: u64 = 18;

/// The time that a transaction with `bytes` bytes of data may take at most: a
/// token, the data and a handshake, each with a stuffed bit after every six,
/// and the gaps.
pub fn transaction_time(speed: Speed, bytes: u32) -> Time {
    let packet = |bits: u64| (16 + bits) * 7 / 6 + 4;
    let data = packet(8 * u64::from(bytes) + 16);
    speed.bits(packet(16) + data + packet(0) + 2 * TIMEOUT)
}

/// Wait until the registers are as `are` says, whether a write has them so or
/// another task.
pub async fn becomes<R>(cx: Cx<R>, are: impl Fn(&R) -> bool) {
    poll_fn(|_| if cx.regs(|regs| are(regs)) { Poll::Ready(()) } else { Poll::Pending }).await;
}

/// Wait for a device, which pulls D+ up at full speed and D- at low speed, for
/// as long as `lasts`.
pub async fn connected<R: 'static>(cx: Cx<R>, phy: &Phy, lasts: Time) -> Speed {
    loop {
        let speed = match phy.levels(cx).map(|level| level == Level::High) {
            [true, false] => Speed::Full,
            [false, true] => Speed::Low,
            _ => {
                phy.changed(cx).await;
                continue;
            }
        };
        if Context::within(&cx, lasts, phy.changed(cx)).await.is_none() {
            return speed;
        }
    }
}

/// Whether no device holds a line high.
pub fn is_gone<R>(cx: Cx<R>, phy: &Phy) -> bool {
    phy.levels(cx).iter().all(|&level| level != Level::High)
}

/// Wait for the device to go for as long as `lasts`, but for while the host
/// resets the bus, as `resets` says.
pub async fn disconnected<R: 'static>(
    cx: Cx<R>,
    phy: &Phy,
    lasts: Time,
    resets: impl Fn(&R) -> bool,
) {
    loop {
        if cx.regs(|regs| resets(regs)) || !is_gone(cx, phy) {
            phy.changed(cx).await;
        } else if Context::within(&cx, lasts, phy.changed(cx)).await.is_none() {
            return;
        }
    }
}

/// Let go of the bus, whatever the host was doing.
pub fn release<R>(cx: Cx<R>, phy: &Phy) {
    phy.connection.release(&cx);
    phy.noe_drive(cx, Drive::High);
}

/// Reset the bus, until a write leaves the registers as `are` says.
pub async fn reset_send<R>(cx: Cx<R>, phy: &Phy, bus: &mut Bus<R>, are: impl Fn(&R) -> bool) {
    phy.noe_drive(cx, Drive::Low);
    bus.reset_send_until(waits(cx, are)).await;
    phy.noe_drive(cx, Drive::High);
}

/// Start the frame with the number `frame`: with a SOF, or for a low-speed
/// device with the strobe that keeps it awake.
pub async fn frame_send<R>(cx: Cx<R>, phy: &Phy, bus: &mut Bus<R>, speed: Speed, frame: u16) {
    match speed {
        Speed::Full | Speed::High => send(cx, phy, bus, speed, &Packet::Sof { frame }).await,
        Speed::Low => {
            phy.noe_drive(cx, Drive::Low);
            bus.keep_alive_send().await;
            phy.noe_drive(cx, Drive::High);
        }
    }
}

/// Send a packet as soon as the bus allows, with NOE low.
pub async fn send<R>(cx: Cx<R>, phy: &Phy, bus: &mut Bus<R>, speed: Speed, packet: &Packet) {
    if let Some(end) = bus.last_end() {
        Context::until(&cx, end + speed.bits(GAP)).await;
    }
    phy.noe_drive(cx, Drive::Low);
    bus.send(packet).await;
    phy.noe_drive(cx, Drive::High);
}

/// Wait for a write, which `written` does, for the time `until`, or for
/// `another` event.
pub async fn next_wait<R: 'static>(
    cx: Cx<R>,
    written: impl Future<Output = ()> + Send,
    until: Option<Time>,
    another: impl Future<Output = ()> + Send,
) {
    let waits = async move {
        match until {
            Some(until) => Context::until(&cx, until).await,
            None => std::future::pending().await,
        }
    };
    let any: [Pin<Box<dyn Future<Output = ()> + Send + '_>>; 3] =
        [Box::pin(written), Box::pin(waits), Box::pin(another)];
    first(any).await;
    // What a write changes on the pins acts from here on.
    cx.clocks(1).await;
}
