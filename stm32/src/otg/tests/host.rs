//! Host mode, with a device on D+ and D- that answers as the test says:
//! sections 72.7 and 72.16.4.

use std::sync::MutexGuard;

use microsim_proto::usb::Speed;
use microsim_proto::usb::packet::{DataPid, TokenPid};

use super::super::host::{AHBERR, NAK, NYET, STALL, XFRC, *};
use super::*;
use crate::full_speed::device::{Device, Log, Reply, Seen};

mod channels;
mod dma;
mod high_speed;
mod hs;
mod port;

/// EPTYP of OTG_HCCHARx, section 72.15.28.
const CONTROL: u32 = 0b00 << 18;
const ISOCHRONOUS: u32 = 0b01 << 18;
/// MCNT for one transaction in a frame.
const ONCE: u32 = 0b01 << 20;

/// A chip that is a host, and the device on its bus.
struct HostBench {
    b: Bench,
    device: Device,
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
    /// A chip whose OTG is a host by FHMOD, with a device of `speed` that is
    /// not connected.
    fn new(speed: Speed) -> HostBench {
        HostBench::of(config(), SLEEP, speed)
    }

    fn of(config: Config, program: &[u8], speed: Speed) -> HostBench {
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
        let mut b = Bench::open(mcu);
        let pins = Pins { dp: b.mcu.pad("PA12").unwrap(), dm: b.mcu.pad("PA11").unwrap() };
        let rails = b.mcu.rails;
        let device = Device::add(&mut b.mcu.sim, rails, pins, speed);
        b.set(reg::GUSBCFG, FHMOD | 0xD << 10 | PHYSEL).pass(Time::from_ms(26));
        b.set(reg::GINTSTS, u32::MAX).set(reg::GCCFG, PWRDWN);
        b.set(reg::GRXFSIZ, 128).set(reg::DIEPTXF0, NON_PERIODIC).set(reg::HPTXFSIZ, PERIODIC);
        b.set(reg::HPRT, PPWR).pass(Time::from_us(10));
        HostBench { b, device }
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
        let pull_up = self.device.pull_up;
        self.b.mcu.sim.drive(pull_up, Drive::PullUp);
        self.pass(Time::from_us(10));
    }

    fn unplug(&mut self) {
        let pull_up = self.device.pull_up;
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
        for n in 0..FS.channels as u32 {
            b.set(channel(n, HCINTMSK), u32::MAX);
        }
    }

    /// Have the device drive K, as for a remote wakeup.
    fn wake_drive(&mut self) -> [DriverId; 2] {
        self.device.wake_drive(&mut self.b.mcu.sim)
    }

    fn wake_release(&mut self, drivers: [DriverId; 2]) {
        drivers.into_iter().for_each(|driver| self.b.mcu.sim.drive(driver, Drive::HighZ));
    }

    fn port_reset(&mut self) {
        self.set(reg::HPRT, PPWR | PRST).pass(Time::from_ms(11));
        self.set(reg::HPRT, PPWR).pass(Time::from_us(5));
    }

    fn log(&self) -> MutexGuard<'_, Log> {
        self.device.log()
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
