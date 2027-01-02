//! A device for the tests of the hosts, which answers as the test says.

use std::collections::VecDeque;
use std::iter;
use std::sync::{Arc, Mutex, MutexGuard};

use microsim_core::ComponentId;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Rails};
use microsim_core::sim::{Sim, TaskCx, Time};
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use microsim_proto::usb::{Connection, Event, Pins, Role, Speed, Transceiver};

/// What the device does with a token.
#[derive(Clone, Debug)]
pub enum Reply {
    Ack,
    Nak,
    Nyet,
    Stall,
    Data(DataPid, Vec<u8>),
    /// Bytes that are no packet.
    Bytes(Vec<u8>),
    Nothing,
}

/// A token that the device has seen.
#[derive(Clone, Debug)]
pub struct Seen {
    /// The number of the last SOF.
    pub frame: u16,
    pub pid: TokenPid,
    pub to: (u8, u8),
    pub data: Option<(DataPid, Vec<u8>)>,
    /// The host has acknowledged what the device sent.
    pub is_acknowledged: bool,
}

#[derive(Debug, Default)]
pub struct Log {
    /// The next answers, with a NAK after the last.
    pub replies: VecDeque<Reply>,
    pub seen: Vec<Seen>,
    pub frames: Vec<(Time, u16)>,
    pub resets: usize,
    pub resumes: usize,
}

/// The device.
pub struct Device {
    log: Arc<Mutex<Log>>,
    pins: Pins,
    rails: Rails,
    speed: Speed,
    pub pull_up: DriverId,
    component: ComponentId,
    connection: Connection,
}

impl Device {
    /// A device of `speed` on `pins` that is not connected. One of high speed
    /// is at full speed on a host that is not capable of it.
    pub fn add(sim: &mut Sim, rails: Rails, pins: Pins, speed: Speed) -> Device {
        let mut part = sim.component_build("U2", None).on(rails);
        let line = if speed == Speed::Low { pins.dm } else { pins.dp };
        // USB 2.0 section 7.1.5.1.
        let pull = Electrical { pull_up: 1500.0, ..Electrical::PLACEHOLDER };
        let pull_up = part.driver_add(line, pull);
        let connection = Connection::new(&mut part, pins, "a USB device");
        let connection = match speed {
            Speed::High => connection.with_high_speed(&mut part, Some(pull_up)),
            Speed::Low | Speed::Full => connection.with_speed(speed),
        };
        let component = part.component();
        let log = Arc::new(Mutex::new(Log::default()));
        let _ = part.spawn({
            let log = log.clone();
            async move |cx| {
                // Until then nothing may hold the lines.
                let index = usize::from(speed == Speed::Low);
                let levels = || cx.nets(|nets| connection.levels(nets, cx.now()));
                while levels()[index] != Level::High {
                    cx.changed(line).await;
                }
                run(cx, Transceiver::connect(cx, connection, Role::Device), log).await;
            }
        });
        Device { log, pins, rails, speed, pull_up, component, connection }
    }

    pub fn log(&self) -> MutexGuard<'_, Log> {
        self.log.lock().unwrap()
    }

    /// Take the device off a bus at high speed, until it takes the silence for
    /// the end of that.
    pub fn leave(&self, sim: &mut Sim) {
        let connection = self.connection;
        let _ = sim.build(self.component).spawn(async move |cx| connection.release(&cx));
    }

    /// Have the device drive K, as for a remote wakeup.
    pub fn wake_drive(&self, sim: &mut Sim) -> [DriverId; 2] {
        let mut part = sim.component_build("a wakeup", None).on(self.rails);
        let pads = [self.pins.dp, self.pins.dm];
        let drivers = pads.map(|pad| part.driver_add(pad, Electrical::PLACEHOLDER));
        let k = match self.speed {
            Speed::Full | Speed::High => [Drive::Low, Drive::High],
            Speed::Low => [Drive::High, Drive::Low],
        };
        iter::zip(drivers, k).for_each(|(driver, level)| part.drive(driver, level));
        drivers
    }
}

/// Be the device.
async fn run(cx: TaskCx, mut bus: Transceiver, log: Arc<Mutex<Log>>) {
    let mut last = 0;
    let mut next = None;
    loop {
        let event = match next.take() {
            Some(event) => event,
            None => bus.next_event().await,
        };
        let (pid, address, endpoint) = match event {
            Event::Packet(Ok(Packet::Sof { frame })) => {
                last = frame;
                log.lock().unwrap().frames.push((bus.last_end().unwrap(), frame));
                continue;
            }
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => (pid, address, endpoint),
            Event::Reset => {
                log.lock().unwrap().resets += 1;
                bus.chirp().await;
                continue;
            }
            Event::Resume => {
                log.lock().unwrap().resumes += 1;
                continue;
            }
            _ => continue,
        };
        let data = match pid {
            TokenPid::In | TokenPid::Ping => None,
            _ => match bus.response_receive().await {
                Some(Ok(Packet::Data { pid, data })) => Some((pid, data)),
                other => panic!("{other:?} after a token"),
            },
        };
        let reply = log.lock().unwrap().replies.pop_front().unwrap_or(Reply::Nak);
        let sends = matches!(reply, Reply::Data(..));
        match reply {
            Reply::Ack => bus.send_next(&Packet::Handshake(HandshakePid::Ack)).await,
            Reply::Nak => bus.send_next(&Packet::Handshake(HandshakePid::Nak)).await,
            Reply::Nyet => bus.send_next(&Packet::Handshake(HandshakePid::Nyet)).await,
            Reply::Stall => bus.send_next(&Packet::Handshake(HandshakePid::Stall)).await,
            Reply::Data(pid, data) => bus.send_next(&Packet::Data { pid, data }).await,
            Reply::Bytes(bytes) => {
                cx.until(bus.next_start()).await;
                bus.bytes_send(&bytes).await;
            }
            Reply::Nothing => {}
        }
        let response = if sends { bus.response_receive().await } else { None };
        // Isochronous data has no handshake, and the next token may follow it.
        if let Some(Ok(packet @ Packet::Token { .. })) = &response {
            next = Some(Event::Packet(Ok(packet.clone())));
        }
        let is_acknowledged = matches!(response, Some(Ok(Packet::Handshake(HandshakePid::Ack))));
        let to = (address, endpoint);
        let seen = Seen { frame: last, pid, to, data, is_acknowledged };
        log.lock().unwrap().seen.push(seen);
    }
}
