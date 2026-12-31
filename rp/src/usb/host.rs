//! The host's side of the bus: RP2040 datasheet section 4.1.2.9.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level, Nets};
use microsim_core::sim::{Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::Packet;
use microsim_proto::usb::{Event, LineState, Role, Speed, Transceiver};

use super::bus::{Bus, Part, act};
use super::{Controller, Usb, Wires};

/// How long a line is high before the host takes that for a device: TDCNN,
/// "at least 2.5 µs" (USB 2.0 section 7.1.7.3 and table 7-13).
const CONNECT: Time = Time::from_ns(2500);

/// How long both lines are low before the host takes the device for gone:
/// TDDIS, of 2 to 2.5 µs (the same).
const DISCONNECT: Time = Time::from_us(2);

/// How long the host resets the bus for: TDRST, of 10 to 20 ms (USB 2.0 table
/// 7-13). The RP2040 datasheet does not say.
const RESET: Time = Time::from_ms(10);

/// The time from one start of frame to the next: they are "transmitted every 1
/// ms" (section 4.1.2.8.4).
const FRAME: Time = Time::from_ms(1);

/// Be the host, for as long as the controller is in host mode.
pub(super) async fn run(cx: Cx<Controller>, wires: Wires) {
    for driver in wires.pull_downs {
        cx.drive(driver, Drive::PullDown);
    }
    // The pull-downs act from here on.
    cx.clocks(1).await;
    loop {
        let speed = connected(cx, wires).await;
        act(cx, |usb| usb.speed_set(Some(speed)));
        let either: [Part; 2] =
            [Box::pin(disconnected(cx, wires)), Box::pin(serve(cx, wires, speed))];
        first(either).await;
        wires.connection.release(&cx);
        act(cx, |usb| usb.speed_set(None));
    }
}

/// The levels of D+ and D− as `[high, high]`.
fn levels(cx: Cx<Controller>, wires: Wires) -> [bool; 2] {
    let now = Context::now(&cx);
    let read = |nets: &Nets| wires.connection.levels(nets, now);
    Context::nets(&cx, read).map(|level| level == Level::High)
}

async fn lines_changed(cx: Cx<Controller>, wires: Wires) {
    first([cx.changed(wires.pins.dp), cx.changed(wires.pins.dm)]).await;
}

/// Wait for a device, which pulls D+ up at full speed and D− at low speed.
async fn connected(cx: Cx<Controller>, wires: Wires) -> Speed {
    loop {
        let speed = match levels(cx, wires) {
            [true, false] => Speed::Full,
            [false, true] => Speed::Low,
            _ => {
                lines_changed(cx, wires).await;
                continue;
            }
        };
        if Context::within(&cx, CONNECT, lines_changed(cx, wires)).await.is_none() {
            return speed;
        }
    }
}

/// Wait for the device to go, but for while the host drives the bus itself.
async fn disconnected(cx: Cx<Controller>, wires: Wires) {
    loop {
        let resets = cx.regs(|controller| controller.usb.block.resets_bus);
        if resets || levels(cx, wires) != [false, false] {
            lines_changed(cx, wires).await;
        } else if Context::within(&cx, DISCONNECT, lines_changed(cx, wires)).await.is_none() {
            return;
        }
    }
}

/// What the host does next.
enum Next {
    Frame,
    Reset,
    Event(Event),
}

/// Talk to the device at `speed`. Returns if a reset finds it gone.
async fn serve(cx: Cx<Controller>, wires: Wires, speed: Speed) {
    let mut bus = Transceiver::connect(cx, wires.connection.with_speed(speed), Role::Host);
    // The model's choice: the datasheet has no word on it. TinyUSB sends the
    // first request to a device without a reset by RESET_BUS, and a device
    // takes none before a reset (USB 2.0 section 9.1.1.3).
    act(cx, |usb| usb.resets_bus = true);
    let mut frame = Context::now(&cx) + FRAME;
    loop {
        match next(cx, &mut bus, frame).await {
            Next::Frame => {
                frame += FRAME;
                frame_start(cx, &mut bus, wires, speed).await;
            }
            Next::Reset => {
                bus.reset_send(RESET).await;
                act(cx, |usb| {
                    usb.resets_bus = false;
                    usb.suspended = false;
                });
                // The device's pull-up acts at once, if it is still there.
                Context::delay(&cx, DISCONNECT).await;
                if levels(cx, wires) == [false, false] {
                    return;
                }
                frame = Context::now(&cx) + FRAME;
            }
            Next::Event(Event::Suspend) => act(cx, Usb::host_suspend),
            Next::Event(Event::Resume) if bus.line_state() == LineState::K => {
                act(cx, Usb::host_resume);
            }
            // Nothing that a device sends on its own is for the host.
            Next::Event(_) => {}
        }
    }
}

/// Wait for what the host does next, with the next frame due at `frame`.
async fn next(cx: Cx<Controller>, bus: &mut Bus, frame: Time) -> Next {
    let mut event = None;
    let which = {
        let resets = async {
            loop {
                let written = cx.written();
                if cx.regs(|controller| controller.usb.block.resets_bus) {
                    return;
                }
                written.await;
            }
        };
        let hears = async { event = Some(bus.next_event().await) };
        let any: [Part; 3] =
            [Box::pin(resets), Box::pin(Context::until(&cx, frame)), Box::pin(hears)];
        first(any).await.0
    };
    match (which, event) {
        (0, _) => Next::Reset,
        (_, Some(event)) => Next::Event(event),
        _ => Next::Frame,
    }
}

/// Start a frame, if firmware has enabled that for the bus's speed: "In Full
/// Speed mode this is done by sending a SOF (start of frame) packet. In Low
/// Speed mode, an EOP (end of packet) is sent".
async fn frame_start(cx: Cx<Controller>, bus: &mut Bus, wires: Wires, speed: Speed) {
    let (starts, suspended) = cx.regs(|controller| {
        let usb = &controller.usb.block;
        (usb.starts_frames(speed), usb.suspended)
    });
    if !starts {
        return;
    }
    if suspended {
        // A transceiver takes a bus for suspended until it hears it resume.
        *bus = Transceiver::connect(cx, wires.connection.with_speed(speed), Role::Host);
        act(cx, |usb| usb.suspended = false);
    }
    match speed {
        Speed::Full => {
            let frame = cx.regs(|controller| controller.usb.block.frame_next);
            bus.send_next(&Packet::Sof { frame }).await;
            act(cx, |usb| usb.frame_sent(frame));
        }
        Speed::Low => bus.keep_alive_send().await,
    }
}
