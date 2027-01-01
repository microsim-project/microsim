//! USB0, with a USB host on USB0_DP and USB0_DM: UM11126 rev 2.8 chapter 40.
//! What USB1 does differently is in [`high`], and its PHY in [`phy`].
//!
//! The tests use the registers and the endpoint list as a debugger would, while
//! the core sleeps.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level, SourceId};
use microsim_core::units::Voltage;
use microsim_core::{Fault, FindingKind};
use microsim_devices::usb::{Exchange, Host};
use microsim_proto::usb::packet::{DataPid, Packet, TokenPid};
use microsim_proto::usb::transaction::{Endpoint, Failure};

use crate::bench::{ANACTRL, Bench, PMC, SYSCON, config};

mod clock;
mod control;
mod endpoints;
mod high;
mod phy;
mod registers;
mod security;
mod suspend;

const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const PRESETCTRLSET2: u32 = SYSCON + 0x128;
const PRESETCTRLCLR2: u32 = SYSCON + 0x148;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const AHBCLKCTRLCLR1: u32 = SYSCON + 0x244;
const USB0CLKSEL: u32 = SYSCON + 0x2A8;
const USB0CLKDIV: u32 = SYSCON + 0x398;
const FRO192M_CTRL: u32 = ANACTRL + 0x10;
const PDRUNCFGSET0: u32 = PMC + 0xC0;
const PDRUNCFGCLR0: u32 = PMC + 0xC8;
const PIO0_22: u32 = 0x4000_1000 + 4 * 22;
const PORTMODE: u32 = 0x400A_2000 + 0x5C;

/// The bits of the device in AHBCLKCTRL1 and of the host in AHBCLKCTRL2.
const USB0_DEV: u32 = 1 << 25;
const USB0_HOSTS: u32 = 1 << 17;
/// That of ANACTRL.
const ANALOG_CTRL: u32 = 1 << 27;
const PDEN_USBFSPHY: u32 = 1 << 11;
/// FRO192M_CTRL after reset, with ENA_96MHZCLK too, and USBCLKADJ.
const FRO: u32 = 0x4080_D01A;
const USBCLKADJ: u32 = 1 << 24;

const USB0: u32 = 0x4008_4000;
const DEVCMDSTAT: u32 = USB0;
const INFO: u32 = USB0 + 0x04;
const EPLISTSTART: u32 = USB0 + 0x08;
const DATABUFSTART: u32 = USB0 + 0x0C;
const LPM: u32 = USB0 + 0x10;
const EPSKIP: u32 = USB0 + 0x14;
const EPINUSE: u32 = USB0 + 0x18;
const EPBUFCFG: u32 = USB0 + 0x1C;
const INTSTAT: u32 = USB0 + 0x20;
const INTEN: u32 = USB0 + 0x24;
const INTSETSTAT: u32 = USB0 + 0x28;
const EPTOGGLE: u32 = USB0 + 0x34;

/// Bits of DEVCMDSTAT.
const DEV_EN: u32 = 1 << 7;
const SETUP: u32 = 1 << 8;
const LPM_SUP: u32 = 1 << 11;
const DCON: u32 = 1 << 16;
const DSUS: u32 = 1 << 17;
const DCON_C: u32 = 1 << 24;
const DSUS_C: u32 = 1 << 25;
const DRES_C: u32 = 1 << 26;
const VBUS_DEBOUNCED: u32 = 1 << 28;
/// What an attached device keeps in it.
const ON: u32 = DEV_EN | LPM_SUP | DCON;

const FRAME_INT: u32 = 1 << 30;
const DEV_INT: u32 = 1 << 31;

/// Bits of the endpoint list.
const ACTIVE: u32 = 1 << 31;
const DISABLED: u32 = 1 << 30;
const STALL: u32 = 1 << 29;
const TR: u32 = 1 << 28;
const RF_TV: u32 = 1 << 27;
const ISOCHRONOUS: u32 = 1 << 26;

const PAGE: u32 = 0x2000_0000;
const LIST: u32 = PAGE + 0x2000;
const REQUEST: u32 = PAGE + 0x2400;
const BUFFER: u32 = PAGE + 0x3000;

/// The word of a buffer at `address` of `length` bytes.
fn entry(bits: u32, length: u32, address: u32) -> u32 {
    bits | length << 16 | (address - PAGE) >> 6
}

/// Where the endpoint list has the word of `buffer` of the physical endpoint
/// `number`.
fn word_of(number: u32, buffer: u32) -> u32 {
    LIST + 8 * number + 4 * buffer
}

/// What supplies the bus.
#[derive(Clone, Copy)]
enum Supply {
    /// That of USB0, which a divider brings to the pin's voltage.
    Pin(DriverId),
    Source(SourceId),
}

struct Usb {
    b: Bench,
    host: Host,
    supply: Supply,
    /// How far the registers are from those of USB0.
    offset: u32,
}

impl Usb {
    /// A chip on a host that supplies it, with all that USB0 needs but DCON,
    /// clocked by the FRO.
    fn ready() -> Usb {
        Usb::on(Bench::sleeping())
    }

    fn on(mut b: Bench) -> Usb {
        let (host, driver) = b.usb_host();
        // IOCON.
        b.write(AHBCLKCTRLSET0, 1 << 13);
        b.write(PIO0_22, 1 << 8 | 7);
        b.write(AHBCLKCTRLSET1, USB0_DEV);
        b.write(AHBCLKCTRLSET2, USB0_HOSTS | ANALOG_CTRL);
        b.write(PORTMODE, 1 << 16);
        b.write(PDRUNCFGCLR0, PDEN_USBFSPHY);
        b.write(FRO192M_CTRL, FRO);
        b.write(USB0CLKDIV, 1);
        b.write(USB0CLKSEL, 3);
        for number in 0..10 {
            b.write(word_of(number, 0), if number < 2 { 0 } else { DISABLED });
            b.write(word_of(number, 1), if number < 2 { 0 } else { DISABLED });
        }
        b.write(word_of(0, 1), entry(0, 0, REQUEST));
        b.write(EPLISTSTART, LIST);
        b.write(DATABUFSTART, PAGE);
        b.wait(Time::from_us(1)).unwrap();
        Usb { b, host, supply: Supply::Pin(driver), offset: 0 }
    }

    /// The same with the device attached, after a reset by the host, with the
    /// interrupts cleared.
    fn attached() -> Usb {
        Usb::ready().attach()
    }

    fn attach(mut self) -> Usb {
        self.write(DEVCMDSTAT, ON);
        self.run(async |mut host| host.reset().await);
        // The host leaves the device this long to recover.
        self.wait(Time::from_ms(10));
        self.write(DEVCMDSTAT, ON | DRES_C | DSUS_C | DCON_C);
        self.write(INTSTAT, !0);
        self
    }

    fn wait(&mut self, time: Time) {
        self.b.wait(time).unwrap();
    }

    /// The address of the register that is at `addr` for USB0.
    fn at(&self, addr: u32) -> u32 {
        let is_own = (USB0..USB0 + 0x1000).contains(&addr);
        addr + if is_own { self.offset } else { 0 }
    }

    fn read(&mut self, addr: u32) -> u32 {
        self.b.read(self.at(addr))
    }

    fn write(&mut self, addr: u32, value: u32) {
        self.b.write(self.at(addr), value);
    }

    /// What a write stops the run with.
    fn refusal(&mut self, addr: u32, value: u32) -> String {
        self.b.refusal(self.at(addr), value)
    }

    /// Have the host supply the bus with `mv`, which USB0 only sees as low or
    /// high.
    fn supply_set(&mut self, mv: i64) {
        match self.supply {
            Supply::Pin(driver) => {
                self.b.drive(driver, if mv > 0 { Drive::High } else { Drive::Low });
            }
            Supply::Source(source) => self.b.0.sim.source_set(source, Voltage::from_mv(mv)),
        }
    }

    /// DEVCMDSTAT without what [`ON`] and the supply set.
    fn status(&mut self) -> u32 {
        self.read(DEVCMDSTAT) & !(ON | VBUS_DEBOUNCED)
    }

    /// The interrupts, but for that of a frame, which are cleared.
    fn interrupts(&mut self) -> u32 {
        let interrupts = self.read(INTSTAT) & !FRAME_INT;
        self.write(INTSTAT, interrupts);
        interrupts
    }

    /// ERR_CODE.
    fn error(&mut self) -> u32 {
        self.read(INFO) >> 11 & 0xF
    }

    fn ram_put(&mut self, address: u32, data: &[u8]) {
        for (address, &byte) in (address..).zip(data) {
            self.b.0.write(address, Size::Byte, byte.into()).unwrap();
        }
    }

    fn ram(&mut self, address: u32, count: u32) -> Vec<u8> {
        let bytes = address..address + count;
        bytes.map(|address| self.b.0.read(address, Size::Byte).unwrap() as u8).collect()
    }

    /// Have the host do `script`, to its end.
    fn try_run<T: Send + 'static, F>(
        &mut self,
        script: impl FnOnce(Host) -> F + Send + 'static,
    ) -> Result<T, Fault>
    where
        F: Future<Output = T> + Send + 'static,
    {
        let host = self.host.clone();
        let mut part = self.b.0.sim.component_build("the test's script", None);
        let task = part.spawn(move |_| script(host));
        for _ in 0..100_000 {
            self.b.wait(Time::from_us(5))?;
            if let Some(result) = self.b.0.sim.result_take(&task) {
                return Ok(result);
            }
        }
        panic!("the host is not done after 500 ms");
    }

    fn run<T: Send + 'static, F>(&mut self, script: impl FnOnce(Host) -> F + Send + 'static) -> T
    where
        F: Future<Output = T> + Send + 'static,
    {
        self.try_run(script).unwrap()
    }

    fn try_setup(&mut self, request: [u8; 8]) -> Result<Result<(), Failure>, Fault> {
        self.try_run(async move |mut host| host.setup(&mut Endpoint::new(0, 0), request).await)
    }

    /// Have the host send a request, and clear its bit of DEVCMDSTAT.
    fn setup(&mut self) {
        self.try_setup([0; 8]).unwrap().unwrap();
        self.write(DEVCMDSTAT, ON | SETUP);
        self.interrupts();
    }

    fn try_out(
        &mut self,
        endpoint: &mut Endpoint,
        data: &[u8],
    ) -> Result<Result<(), Failure>, Fault> {
        let (mut own, data) = (*endpoint, data.to_vec());
        let done = self.try_run(async move |mut host| {
            let result = host.out(&mut own, &data).await;
            (own, result)
        });
        let (after, result) = done?;
        *endpoint = after;
        Ok(result)
    }

    /// An OUT to `endpoint`, which keeps its toggle.
    fn out(&mut self, endpoint: &mut Endpoint, data: &[u8]) -> Result<(), Failure> {
        self.try_out(endpoint, data).unwrap()
    }

    fn try_in(&mut self, endpoint: &mut Endpoint) -> Result<Result<Vec<u8>, Failure>, Fault> {
        let mut own = *endpoint;
        let (after, result) = self.try_run(async move |mut host| {
            let result = host.r#in(&mut own).await;
            (own, result)
        })?;
        *endpoint = after;
        Ok(result)
    }

    fn r#in(&mut self, endpoint: &mut Endpoint) -> Result<Vec<u8>, Failure> {
        self.try_in(endpoint).unwrap()
    }

    #[track_caller]
    fn assert_clean(&self) {
        assert_eq!(self.b.findings(), []);
    }
}

/// An endpoint that starts with DATA1, as those of a control transfer do after
/// its SETUP.
fn control() -> Endpoint {
    Endpoint { toggle: DataPid::Data1, ..Endpoint::new(0, 0) }
}
