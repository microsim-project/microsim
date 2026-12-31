//! The USBD, with a USB host on D+ and D-. 4413_417 v1.11 section 6.35.
//!
//! The tests use the registers as a debugger would, while the core sleeps.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Level, SourceId};
use microsim_core::units::Voltage;
use microsim_core::{Fault, FindingKind};
use microsim_devices::usb::Host;
use microsim_nrf::nrf52840::{Config, Standalone, device};
use microsim_proto::usb::packet::DataPid;
use microsim_proto::usb::transaction::{Endpoint, Failure};

use crate::chip::{Bus, crystal_place, idle, idle_of, level, usb_host, wait};

mod bulk;
mod control;
mod iso;
mod power;
mod suspend;

const POWER: u32 = 0x4000_0000;
const HFCLKSTART: u32 = POWER;
const HFCLKSTOP: u32 = POWER + 0x004;
const HFCLKSTARTED: u32 = POWER + 0x100;
const USBPWRRDY: u32 = POWER + 0x124;
const USBREGSTATUS: u32 = POWER + 0x438;

const USBD: u32 = 0x4002_7000;
const STARTEPIN0: u32 = USBD + 0x004;
const STARTEPOUT0: u32 = USBD + 0x028;
const EP0RCVOUT: u32 = USBD + 0x04C;
const EP0STATUS: u32 = USBD + 0x050;
const EP0STALL: u32 = USBD + 0x054;
const DPDMDRIVE: u32 = USBD + 0x058;
const DPDMNODRIVE: u32 = USBD + 0x05C;
const USBRESET: u32 = USBD + 0x100;
const STARTED: u32 = USBD + 0x104;
const ENDEPIN0: u32 = USBD + 0x108;
const EP0DATADONE: u32 = USBD + 0x128;
const ENDEPOUT0: u32 = USBD + 0x130;
const SOF: u32 = USBD + 0x154;
const USBEVENT: u32 = USBD + 0x158;
const EP0SETUP: u32 = USBD + 0x15C;
const EPDATA: u32 = USBD + 0x160;
const SHORTS: u32 = USBD + 0x200;
const INTENSET: u32 = USBD + 0x304;
const EVENTCAUSE: u32 = USBD + 0x400;
const HALTED_IN: u32 = USBD + 0x420;
const HALTED_OUT: u32 = USBD + 0x444;
const EPSTATUS: u32 = USBD + 0x468;
const EPDATASTATUS: u32 = USBD + 0x46C;
const USBADDR: u32 = USBD + 0x470;
const BMREQUESTTYPE: u32 = USBD + 0x480;
const FRAMECNTR: u32 = USBD + 0x520;
const SIZE_EPOUT0: u32 = USBD + 0x4A0;
const ENABLE: u32 = USBD + 0x500;
const USBPULLUP: u32 = USBD + 0x504;
const DPDMVALUE: u32 = USBD + 0x508;
const DTOGGLE: u32 = USBD + 0x50C;
const EPINEN: u32 = USBD + 0x510;
const EPOUTEN: u32 = USBD + 0x514;
const EPSTALL: u32 = USBD + 0x518;
const ISOSPLIT: u32 = USBD + 0x51C;
const LOWPOWER: u32 = USBD + 0x52C;
const ISOINCONFIG: u32 = USBD + 0x530;
const EPIN0: u32 = USBD + 0x600;
const EPOUT0: u32 = USBD + 0x700;
/// How far the registers of the channels are apart.
const CHANNEL: u32 = 0x14;
/// The registers of a channel, from its base.
const MAXCNT: u32 = 0x4;
const AMOUNT: u32 = 0x8;

/// READY of EVENTCAUSE.
const READY: u32 = 1 << 11;

const RAM: u32 = 0x2000_0000;

struct Bench {
    mcu: Standalone,
    host: Host,
    vbus: SourceId,
}

impl Bench {
    /// A chip with a crystal, whose firmware sleeps, plugged into a host that
    /// supplies it and has done nothing else yet.
    fn new() -> Bench {
        let mut mcu = idle();
        crystal_place(&mut mcu, ["XC1", "XC2"], 32_000_000, None);
        let (host, vbus) = usb_host(&mut mcu);
        let mut bench = Bench { mcu, host, vbus };
        bench.wait(Time::from_us(1));
        bench
    }

    /// The same with the HFXO and the USBD on, and their supply ready, by
    /// figure 202.
    fn ready() -> Bench {
        let mut bench = Bench::new();
        bench.mcu.set(HFCLKSTART, 1);
        bench.mcu.set(ENABLE, 1);
        bench.wait(Time::from_us(1100));
        for event in [HFCLKSTARTED, USBPWRRDY, USBEVENT] {
            assert!(bench.took(event), "{event:#x}");
        }
        bench.mcu.set(EVENTCAUSE, READY);
        bench
    }

    /// The same with the pull-up connected, after a reset by the host.
    fn attached() -> Bench {
        let mut bench = Bench::ready();
        bench.mcu.set(USBPULLUP, 1);
        bench.run(async |mut host| host.reset().await);
        // The host leaves the device this long to recover.
        bench.wait(Time::from_ms(10));
        assert!(bench.took(USBRESET));
        bench.took(SOF);
        bench
    }

    fn wait(&mut self, time: Time) {
        wait(&mut self.mcu, time);
    }

    /// Whether the event came since the last time.
    fn took(&mut self, event: u32) -> bool {
        let came = self.mcu.get(event) == 1;
        if came {
            self.mcu.set(event, 0);
        }
        came
    }

    /// Why a write of `value` to `register` is refused.
    fn refused(&mut self, register: u32, value: u32) -> String {
        self.mcu.try_set(register, value).unwrap_err().to_string()
    }

    fn ram_put(&mut self, address: u32, data: &[u8]) {
        for (address, &byte) in (address..).zip(data) {
            self.mcu.write(address, Size::Byte, byte.into()).unwrap();
        }
    }

    fn ram(&mut self, address: u32, count: u32) -> Vec<u8> {
        let bytes = address..address + count;
        bytes.map(|address| self.mcu.read(address, Size::Byte).unwrap() as u8).collect()
    }

    /// Have the host do `script`, to its end.
    fn run<T: Send + 'static, F>(&mut self, script: impl FnOnce(Host) -> F + Send + 'static) -> T
    where
        F: Future<Output = T> + Send + 'static,
    {
        self.try_run_with(script, |_| {}).unwrap()
    }

    /// Have the host do `script`, while `firmware` looks at the registers every
    /// 5 µs.
    fn try_run_with<T: Send + 'static, F>(
        &mut self,
        script: impl FnOnce(Host) -> F + Send + 'static,
        mut firmware: impl FnMut(&mut Bench),
    ) -> Result<T, Fault>
    where
        F: Future<Output = T> + Send + 'static,
    {
        let host = self.host.clone();
        let mut part = self.mcu.sim.component_build("the test's script", None);
        let task = part.spawn(move |_| script(host));
        for _ in 0..200_000 {
            let end = self.mcu.now() + Time::from_us(5);
            self.mcu.advance_to(end)?;
            if let Some(result) = self.mcu.sim.result_take(&task) {
                return Ok(result);
            }
            firmware(self);
        }
        panic!("the host is not done after 1 s");
    }

    fn setup(&mut self, request: [u8; 8]) -> Result<(), Failure> {
        self.run(async move |mut host| host.setup(&mut Endpoint::new(0, 0), request).await)
    }

    /// An OUT to `endpoint`, which keeps its toggle.
    fn out(&mut self, endpoint: &mut Endpoint, data: &[u8]) -> Result<(), Failure> {
        let (mut own, data) = (*endpoint, data.to_vec());
        let (after, result) = self.run(async move |mut host| {
            let result = host.out(&mut own, &data).await;
            (own, result)
        });
        *endpoint = after;
        result
    }

    fn r#in(&mut self, endpoint: &mut Endpoint) -> Result<Vec<u8>, Failure> {
        let mut own = *endpoint;
        let (after, result) = self.run(async move |mut host| {
            let result = host.r#in(&mut own).await;
            (own, result)
        });
        *endpoint = after;
        result
    }

    /// The findings that a test does not expect.
    #[track_caller]
    fn assert_clean(&self) {
        let findings = self.mcu.sim.findings();
        let findings: Vec<_> =
            findings.iter().filter(|finding| finding.kind == FindingKind::Protocol).collect();
        assert!(findings.is_empty(), "{findings:?}");
    }
}
