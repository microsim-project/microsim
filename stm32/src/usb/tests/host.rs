//! Host mode, with a device on D+ and D- that answers as the test says:
//! sections 71.4.4, 71.4.6 and 71.6.7.

use std::sync::MutexGuard;

use microsim_core::FindingKind;
use microsim_proto::usb::packet::{DataPid, Packet, TokenPid};

use super::*;
use crate::full_speed::device::{Device, Log, Reply, Seen};

mod channels;
mod double;
mod port;

/// USB_CNTR of a host that runs.
const RUNS: u32 = HOST;
/// The device's address.
const ADDRESS: u32 = 5 << 16;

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

impl HostBench {
    /// A chip whose USB is a host, with a device of `speed` that is not
    /// connected.
    fn new(speed: Speed) -> HostBench {
        HostBench::of(config(), SLEEP, speed)
    }

    fn of(config: Config, program: &[u8], speed: Speed) -> HostBench {
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
        let pins = Pins { dp: mcu.pad("PA12").unwrap(), dm: mcu.pad("PA11").unwrap() };
        let rails = mcu.rails;
        let device = Device::add(&mut mcu.sim, rails, pins, speed);
        let mut b = Bench::open(mcu);
        b.set(reg::CNTR, HOST | PDWN | USBRST).set(reg::CNTR, HOST | PDWN);
        b.set(reg::BCDR, DPPU_DPD).set(reg::CNTR, RUNS).set(reg::ISTR, 0).pass(Time::from_us(5));
        HostBench { b, device }
    }

    /// The same with the device connected and reset.
    fn ready(speed: Speed) -> HostBench {
        let mut b = HostBench::new(speed);
        b.plug();
        b.port_reset();
        b.set(reg::ISTR, 0);
        b
    }

    // As those of the bench, for a chain that goes on with the device's.

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut HostBench {
        self.b.set(offset, value);
        self
    }

    #[track_caller]
    fn pass(&mut self, span: Time) -> &mut HostBench {
        self.b.pass(span);
        self
    }

    fn chep_set(&mut self, n: u32, value: u32) -> &mut HostBench {
        self.b.chep_set(n, value);
        self
    }

    fn load(&mut self, n: u32, which: u32, data: &[u8]) -> &mut HostBench {
        self.b.load(n, which, data);
        self
    }

    fn describe(&mut self, n: u32, which: u32, count: u32) -> &mut HostBench {
        self.b.describe(n, which, count);
        self
    }

    fn plug(&mut self) {
        let pull_up = self.device.pull_up;
        self.b.mcu.sim.drive(pull_up, Drive::PullUp);
        self.pass(Time::from_us(1));
    }

    fn unplug(&mut self) {
        let pull_up = self.device.pull_up;
        self.b.mcu.sim.drive(pull_up, Drive::HighZ);
        self.pass(Time::from_us(20));
    }

    fn port_reset(&mut self) {
        self.set(reg::CNTR, RUNS | USBRST).pass(Time::from_ms(11));
        self.set(reg::CNTR, RUNS).pass(Time::from_us(20));
    }

    /// Have the device drive K, as for a remote wakeup.
    fn wake_drive(&mut self) -> [DriverId; 2] {
        self.device.wake_drive(&mut self.b.mcu.sim)
    }

    fn wake_release(&mut self, drivers: [DriverId; 2]) {
        drivers.into_iter().for_each(|driver| self.b.mcu.sim.drive(driver, Drive::HighZ));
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

    /// The tokens that the device has seen, with the endpoints.
    fn tokens(&self) -> Vec<(TokenPid, u8)> {
        self.log().seen.iter().map(|seen| (seen.pid, seen.to.1)).collect()
    }

    /// Pass time up to the start of the next frame, and a microsecond more.
    fn frame(&mut self) -> &mut HostBench {
        self.set(reg::ISTR, !SOF);
        while self.read(reg::ISTR) & SOF == 0 {
            self.pass(Time::from_us(1));
        }
        self
    }
}
