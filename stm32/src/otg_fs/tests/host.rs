//! Host mode, with a device on D+ and D- that answers as the test says:
//! sections 72.7 and 72.16.4.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use microsim_core::sim::TaskCx;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use microsim_proto::usb::{Connection, Event, Role, Speed, Transceiver};

use super::super::host::{NAK, STALL, XFRC, *};
use super::*;

mod channels;
mod port;

/// EPTYP of OTG_HCCHARx, section 72.15.28.
const CONTROL: u32 = 0b00 << 18;
const ISOCHRONOUS: u32 = 0b01 << 18;
/// MCNT for one transaction in a frame.
const ONCE: u32 = 0b01 << 20;

/// What the device does with a token.
#[derive(Clone, Debug)]
enum Reply {
    Ack,
    Nak,
    Stall,
    Data(DataPid, Vec<u8>),
    /// Bytes that are no packet.
    Bytes(Vec<u8>),
    Nothing,
}

/// A token that the device has seen.
#[derive(Clone, Debug)]
struct Seen {
    /// The number of the last SOF.
    frame: u16,
    pid: TokenPid,
    to: (u8, u8),
    data: Option<(DataPid, Vec<u8>)>,
    /// The host has acknowledged what the device sent.
    is_acknowledged: bool,
}

#[derive(Debug, Default)]
struct Log {
    /// The next answers, with a NAK after the last.
    replies: VecDeque<Reply>,
    seen: Vec<Seen>,
    frames: Vec<(Time, u16)>,
    resets: usize,
    resumes: usize,
}

/// A chip that is a host, and the device on its bus.
struct HostBench {
    b: Bench,
    log: Arc<Mutex<Log>>,
    pull_up: DriverId,
}

impl std::ops::Deref for HostBench {
    type Target = Bench;

    fn deref(&self) -> &Bench {
        &self.b
    }
}

impl std::ops::DerefMut for HostBench {
    fn deref_mut(&mut self) -> &mut Bench {
        &mut self.b
    }
}

/// The FIFOs: 128 words to receive, 128 for non-periodic transfers and 64 for
/// periodic ones, which is all of the RAM.
const NON_PERIODIC: u32 = 128 << 16 | 128;
const PERIODIC: u32 = 64 << 16 | 256;

/// The register of channel `n`.
const fn channel(n: u32, register: u32) -> u32 {
    reg::HCCHAR0 + reg::STRIDE * n + register
}

/// OTG_HCCHARx for an endpoint of device 5.
const fn to(endpoint: u32, kind: u32, most: u32) -> u32 {
    5 << 22 | kind | endpoint << 11 | most
}

impl HostBench {
    /// A chip whose OTG_FS is a host by FHMOD, with a device of `speed` that is
    /// not connected.
    fn new(speed: Speed) -> HostBench {
        HostBench::of(config(), SLEEP, speed)
    }

    fn of(config: Config, program: &[u8], speed: Speed) -> HostBench {
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
        let mut b = Bench::open(mcu);
        let pins = Pins { dp: b.mcu.pad("PA12").unwrap(), dm: b.mcu.pad("PA11").unwrap() };
        let mut part = b.mcu.sim.component_build("U2", None).on(b.mcu.rails);
        let line = if speed == Speed::Full { pins.dp } else { pins.dm };
        // USB 2.0 section 7.1.5.1.
        let pull = Electrical { pull_up: 1500.0, ..Electrical::PLACEHOLDER };
        let pull_up = part.driver_add(line, pull);
        let connection = Connection::new(&mut part, pins, "a USB device").with_speed(speed);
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
                device(cx, Transceiver::connect(cx, connection, Role::Device), log, speed).await;
            }
        });
        drop(part);
        b.set(reg::GUSBCFG, FHMOD | 0xD << 10 | PHYSEL).pass(Time::from_ms(26));
        b.set(reg::GINTSTS, u32::MAX).set(reg::GCCFG, PWRDWN);
        b.set(reg::GRXFSIZ, 128).set(reg::DIEPTXF0, NON_PERIODIC).set(reg::HPTXFSIZ, PERIODIC);
        b.set(reg::HPRT, PPWR).pass(Time::from_us(10));
        HostBench { b, log, pull_up }
    }

    // As those of the bench, for a chain that goes on with the device's.

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut HostBench {
        self.b.set(offset, value);
        self
    }

    #[track_caller]
    fn push(&mut self, n: u32, packet: &[u8]) -> &mut HostBench {
        self.b.push(n, packet);
        self
    }

    #[track_caller]
    fn pass(&mut self, span: Time) -> &mut HostBench {
        self.b.pass(span);
        self
    }

    fn plug(&mut self) {
        let pull_up = self.pull_up;
        self.b.mcu.sim.drive(pull_up, Drive::PullUp);
        self.pass(Time::from_us(10));
    }

    fn unplug(&mut self) {
        let pull_up = self.pull_up;
        self.b.mcu.sim.drive(pull_up, Drive::HighZ);
        self.pass(Time::from_us(10));
    }

    /// The same after the steps of section 72.16.2: a device at `speed` that is
    /// connected and has been reset.
    fn ready(speed: Speed) -> HostBench {
        let mut b = HostBench::new(speed);
        b.connect(speed);
        b
    }

    fn connect(&mut self, speed: Speed) {
        let b = self;
        b.plug();
        b.port_reset();
        let (clock, clocks) = if speed == Speed::Full { (MHZ_48, 48_000) } else { (MHZ_6, 6_000) };
        b.set(reg::HCFG, clock).set(reg::HFIR, clocks);
        b.set(reg::HPRT, PPWR | PCDET | PENCHNG);
        for n in 0..CHANNELS as u32 {
            b.set(channel(n, HCINTMSK), u32::MAX);
        }
    }

    /// Have the device drive K, as for a remote wakeup.
    fn wake_drive(&mut self, speed: Speed) -> [DriverId; 2] {
        let b = &mut self.b;
        let pads = ["PA12", "PA11"].map(|name| b.mcu.pad(name).unwrap());
        let mut part = b.mcu.sim.component_build("a wakeup", None).on(b.mcu.rails);
        let drivers = pads.map(|pad| part.driver_add(pad, Electrical::PLACEHOLDER));
        let k = match speed {
            Speed::Full => [Drive::Low, Drive::High],
            Speed::Low => [Drive::High, Drive::Low],
        };
        iter::zip(drivers, k).for_each(|(driver, level)| part.drive(driver, level));
        drivers
    }

    fn wake_release(&mut self, drivers: [DriverId; 2]) {
        drivers.into_iter().for_each(|driver| self.b.mcu.sim.drive(driver, Drive::HighZ));
    }

    fn port_reset(&mut self) {
        self.set(reg::HPRT, PPWR | PRST).pass(Time::from_ms(11));
        self.set(reg::HPRT, PPWR).pass(Time::from_us(5));
    }

    fn log(&self) -> std::sync::MutexGuard<'_, Log> {
        self.log.lock().unwrap()
    }

    fn replies(&mut self, replies: impl IntoIterator<Item = Reply>) -> &mut HostBench {
        self.log().replies.extend(replies);
        self
    }

    fn seen(&self) -> Vec<Seen> {
        self.log().seen.clone()
    }

    /// Enable channel `n` for a transfer.
    fn start(&mut self, n: u32, config: u32, pid: u32, packets: u32, bytes: u32) -> &mut Self {
        self.set(channel(n, HCTSIZ), pid << 29 | size(packets, bytes));
        self.set(channel(n, 0), config | CHENA);
        self
    }

    fn interrupts(&mut self, n: u32) -> u32 {
        self.read(channel(n, HCINTX))
    }

    /// The times of the SOFs in the log that are after `from`.
    fn frames(&self, from: Time) -> Vec<(Time, u16)> {
        self.log().frames.iter().copied().filter(|&(at, _)| at > from).collect()
    }
}

/// Be the device.
async fn device(cx: TaskCx, mut bus: Transceiver, log: Arc<Mutex<Log>>, speed: Speed) {
    let mut last = 0;
    loop {
        let (pid, address, endpoint) = match bus.next_event().await {
            Event::Packet(Ok(Packet::Sof { frame })) => {
                last = frame;
                log.lock().unwrap().frames.push((bus.last_end().unwrap(), frame));
                continue;
            }
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => (pid, address, endpoint),
            Event::Reset => {
                log.lock().unwrap().resets += 1;
                continue;
            }
            Event::Resume => {
                log.lock().unwrap().resumes += 1;
                continue;
            }
            _ => continue,
        };
        let data = match pid {
            TokenPid::In => None,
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
            Reply::Stall => bus.send_next(&Packet::Handshake(HandshakePid::Stall)).await,
            Reply::Data(pid, data) => bus.send_next(&Packet::Data { pid, data }).await,
            Reply::Bytes(bytes) => {
                let end = bus.last_end().unwrap();
                cx.until(end + speed.bits(2)).await;
                bus.bytes_send(&bytes).await;
            }
            Reply::Nothing => {}
        }
        let is_acknowledged = sends
            && matches!(
                bus.response_receive().await,
                Some(Ok(Packet::Handshake(HandshakePid::Ack)))
            );
        let to = (address, endpoint);
        let seen = Seen { frame: last, pid, to, data, is_acknowledged };
        log.lock().unwrap().seen.push(seen);
    }
}
