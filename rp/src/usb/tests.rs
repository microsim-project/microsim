//! Tests of the USB controller against section 4.1 of the RP2040 datasheet,
//! build 4c5ccacb2c2f, and section 12.7 of the RP2350's, build f6dffdf503a8,
//! with a USB host on the pins.
//!
//! Most run on both chips, which share the controller: "Existing software for
//! the RP2040 USB controller will continue to work" but for PHY_ISO (section
//! 12.7.2). Where a test of both cites only the RP2040's datasheet, the
//! RP2350's says the same.
//!
//! `clk_usb` is the USB PLL's 48 MHz, and `clk_sys` the system PLL's 62.5 MHz.
//! The tests set the controller up as the datasheet's example does (section
//! 4.1.3.2.1).

use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive};
use microsim_core::units::Frequency;
use microsim_devices::usb::{Exchange, Host};
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use microsim_proto::usb::transaction::{Endpoint as Pipe, Failure};

use super::*;
use crate::both::{Chip, Kind, on_both};

mod device;
mod host;
mod polls;
mod registers;
#[cfg(feature = "rp2350")]
mod rp2350;
mod transfers;

const DPSRAM: u32 = 0x5010_0000;
const REGS: u32 = 0x5011_0000;
const SET: u32 = 0x2000;
const CLEAR: u32 = 0x3000;
/// The controller's name in RESETS.
const USBCTRL: &str = "USBCTRL_REGS";

/// ENABLE of CLK_USB_CTRL, with the USB PLL as the source.
const CLK_USB_ON: u32 = 1 << 11;

/// Where a chip has the registers for its clocks: section 2.15.7 of the
/// RP2040's datasheet and section 8.1.6 of the RP2350's.
struct Clocks {
    sys_ctrl: u32,
    usb_ctrl: u32,
    usb_div: u32,
    /// Where INT is in CLK_USB_DIV.
    int_shift: u32,
    xosc: u32,
    pll_sys: u32,
    pll_usb: u32,
}

const RP2040_CLOCKS: Clocks = Clocks {
    sys_ctrl: 0x4000_803C,
    usb_ctrl: 0x4000_8054,
    usb_div: 0x4000_8058,
    int_shift: 8,
    xosc: 0x4002_4000,
    pll_sys: 0x4002_8000,
    pll_usb: 0x4002_C000,
};

const RP2350_CLOCKS: Clocks = Clocks {
    sys_ctrl: 0x4001_003C,
    usb_ctrl: 0x4001_0060,
    usb_div: 0x4001_0064,
    int_shift: 16,
    xosc: 0x4004_8000,
    pll_sys: 0x4005_0000,
    pll_usb: 0x4005_8000,
};

fn clocks(kind: Kind) -> Clocks {
    kind.pick(RP2040_CLOCKS, RP2350_CLOCKS)
}

/// The number of USBCTRL_IRQ (section 2.3.2, and section 3.2 of the RP2350's
/// datasheet).
fn interrupt(kind: Kind) -> u32 {
    kind.pick(5, 14)
}

// The offsets of buffer control registers (table 415), and their bits for
// buffer 0 (table 417).
const EP0_IN: u32 = 0x80;
const EP0_OUT: u32 = 0x84;
const FULL: u32 = 1 << 15;
const LAST: u32 = 1 << 14;
const DATA1: u32 = 1 << 13;
const SELECT_0: u32 = 1 << 12;
const STALL: u32 = 1 << 11;
const AVAILABLE: u32 = 1 << 10;

struct Bench {
    chip: Chip,
    /// What is on the bus if the chip is the device.
    host: Option<Host>,
}

impl Bench {
    /// A chip with its USB controller out of reset and clocked, and a host that
    /// has done nothing yet.
    fn new(kind: Kind) -> Bench {
        Bench::plugged(Bench::unplugged(kind))
    }

    /// The same with an RP2040 of the silicon revision `name`.
    #[cfg(feature = "rp2040")]
    fn of_revision(name: &str) -> Bench {
        Bench::plugged(Bench::clocked(Chip::rp2040_of_revision(name)))
    }

    fn plugged(mut bench: Bench) -> Bench {
        let [dp, dm] = bench.pads();
        let rails = bench.chip.rails();
        let mut j1 = bench.chip.sim().component_build("J1", None).on(rails);
        let pulls = Electrical { pull_down: 15_000.0, ..Electrical::PLACEHOLDER };
        for net in [dp, dm] {
            let pull_down = j1.driver_add(net, pulls);
            j1.drive(pull_down, Drive::PullDown);
        }
        bench.host = Some(Host::new(&mut j1, Pins { dp, dm }, "a USB host"));
        bench
    }

    /// The same with nothing on the bus.
    fn unplugged(kind: Kind) -> Bench {
        Bench::clocked(kind.chip())
    }

    /// `chip` with its clocks running and its USB controller out of reset.
    fn clocked(mut chip: Chip) -> Bench {
        let kind = chip.kind();
        let clocks = clocks(kind);
        chip.crystal_add(Crystal::new(Frequency::from_mhz(12)));
        chip.write(clocks.xosc + 0xC, Size::Word, 1).unwrap();
        chip.write(clocks.xosc, Size::Word, 0xFAB_AA0).unwrap();
        chip.advance_to(chip.now() + Time::from_us(22)).unwrap();
        for (name, pll, fbdiv, prim) in [
            ("PLL_SYS", clocks.pll_sys, 125, 6 << 16 | 4 << 12),
            ("PLL_USB", clocks.pll_usb, 100, 5 << 16 | 5 << 12),
        ] {
            chip.release(name);
            chip.write(pll + 0x8, Size::Word, fbdiv).unwrap();
            chip.write(pll + 0x4, Size::Word, 0xC).unwrap();
            chip.write(pll + 0xC, Size::Word, prim).unwrap();
            chip.write(pll + 0x4, Size::Word, 0x4).unwrap();
        }
        chip.advance_to(chip.now() + crate::pll::LOCK_TIME + Time::from_us(1)).unwrap();
        if kind.is_rp2350() {
            // It starts on the auxiliary source, which cannot change under it.
            chip.write(clocks.sys_ctrl, Size::Word, 2 << 5).unwrap();
        }
        chip.write(clocks.sys_ctrl, Size::Word, 0).unwrap();
        chip.write(clocks.sys_ctrl, Size::Word, 1).unwrap();
        chip.write(clocks.usb_ctrl, Size::Word, CLK_USB_ON).unwrap();
        chip.release(USBCTRL);
        Bench { chip, host: None }
    }

    /// Without the fixes of the RP2350, which the RP2040 has not.
    fn unfixed(mut self) -> Bench {
        if self.chip.kind().is_rp2350() {
            self.set(LINESTATE_TUNING, 0);
        }
        self
    }

    fn pads(&self) -> [NetId; 2] {
        ["USB_DP", "USB_DM"].map(|name| self.chip.pad(name))
    }

    fn host(&self) -> Host {
        self.host.clone().expect("the chip is the device")
    }

    /// The same with the controller set up, but not attached.
    fn ready(kind: Kind) -> Bench {
        let mut bench = Bench::new(kind);
        bench.set_up();
        bench
    }

    fn set_up(&mut self) {
        self.set(USB_MUXING, TO_PHY | SOFTCON);
        self.set(USB_PWR, VBUS_DETECT | VBUS_DETECT_OVERRIDE_EN);
        self.set(MAIN_CTRL, CONTROLLER_EN);
        self.set(SIE_CTRL, EP0_INT_1BUF);
    }

    /// The same with the device attached, and reset by the host.
    fn attached(kind: Kind) -> Bench {
        Bench::ready(kind).attach()
    }

    fn attach(mut self) -> Bench {
        self.set(SIE_CTRL + SET, PULLUP_EN);
        self.run(async |mut host| host.reset().await);
        // The host leaves the device this long to recover.
        self.wait(Time::from_ms(10));
        self.status_clear();
        self
    }

    fn status_clear(&mut self) {
        self.set(SIE_STATUS, 0xFFFF_FFFF);
        self.get(SOF_RD);
    }

    fn wait(&mut self, span: Time) {
        self.try_wait(span).unwrap();
    }

    fn try_wait(&mut self, span: Time) -> Result<(), String> {
        let end = self.chip.now() + span;
        self.chip.advance_to(end).map(|_| ()).map_err(|fault| fault.to_string())
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.chip.read(REGS + offset, Size::Word).unwrap()
    }

    fn set(&mut self, offset: u32, value: u32) {
        self.chip.write(REGS + offset, Size::Word, value).unwrap();
    }

    /// Why a register cannot be written.
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.chip.write(REGS + offset, Size::Word, value).unwrap_err().to_string()
    }

    /// A word of the DPSRAM.
    fn word(&mut self, offset: u32) -> u32 {
        self.chip.read(DPSRAM + offset, Size::Word).unwrap()
    }

    fn put(&mut self, offset: u32, value: u32) {
        self.chip.write(DPSRAM + offset, Size::Word, value).unwrap();
    }

    /// Write a buffer control register as section 4.1.2.7.1 has it: AVAILABLE
    /// comes a cycle of `clk_usb` after the rest.
    fn arm(&mut self, register: u32, value: u32) {
        self.put(register, value & !(AVAILABLE << 16 | AVAILABLE));
        self.wait(Time::from_ns(21));
        self.put(register, value);
    }

    fn load(&mut self, offset: u32, data: &[u8]) {
        for (address, &byte) in (DPSRAM + offset..).zip(data) {
            self.chip.write(address, Size::Byte, byte.into()).unwrap();
        }
    }

    fn unload(&mut self, offset: u32, count: u32) -> Vec<u8> {
        let bytes = DPSRAM + offset..DPSRAM + offset + count;
        bytes.map(|address| self.chip.read(address, Size::Byte).unwrap() as u8).collect()
    }

    /// Whether the interrupt is requested.
    fn interrupted(&mut self) -> bool {
        self.wait(Time::from_us(1));
        let line = interrupt(self.chip.kind());
        self.chip.interrupts(self.chip.cycles()) >> line & 1 != 0
    }

    /// Have the host do `script`, to its end.
    fn run<T: Send + 'static, F>(&mut self, script: impl FnOnce(Host) -> F + Send + 'static) -> T
    where
        F: Future<Output = T> + Send + 'static,
    {
        self.try_run(script).unwrap()
    }

    fn try_run<T: Send + 'static, F>(
        &mut self,
        script: impl FnOnce(Host) -> F + Send + 'static,
    ) -> Result<T, String>
    where
        F: Future<Output = T> + Send + 'static,
    {
        let host = self.host();
        let mut part = self.chip.sim().component_build("the test's script", None);
        let task = part.spawn(move |_| script(host));
        for _ in 0..20_000 {
            self.try_wait(Time::from_us(5))?;
            if let Some(result) = self.chip.sim().result_take(&task) {
                return Ok(result);
            }
        }
        panic!("the host is not done after 100 ms");
    }

    fn setup(&mut self, request: [u8; 8]) {
        self.run(async move |mut host| host.setup(&mut Pipe::new(0, 0), request).await).unwrap();
    }

    /// An OUT to `pipe`, which keeps its toggle.
    fn out(&mut self, pipe: &mut Pipe, data: &[u8]) -> Result<(), Failure> {
        let (mut own, data) = (*pipe, data.to_vec());
        let (after, result) = self.run(async move |mut host| {
            let result = host.out(&mut own, &data).await;
            (own, result)
        });
        *pipe = after;
        result
    }

    fn r#in(&mut self, pipe: &mut Pipe) -> Result<Vec<u8>, Failure> {
        let mut own = *pipe;
        let (after, result) = self.run(async move |mut host| {
            let result = host.r#in(&mut own).await;
            (own, result)
        });
        *pipe = after;
        result
    }

    /// An isochronous IN to endpoint 1.
    fn isochronous_in(&mut self) -> Result<Vec<u8>, Failure> {
        let pipe = Pipe { max_packet: 1023, ..Pipe::new(0, 1) };
        self.run(async move |mut host| host.isochronous_in(&pipe).await)
    }

    /// Have the host send `packets`, and return what the device answers to the
    /// last of them.
    fn answer(&mut self, packets: Vec<Vec<u8>>) -> Option<Packet> {
        self.try_answer(packets).unwrap()
    }

    fn try_answer(&mut self, packets: Vec<Vec<u8>>) -> Result<Option<Packet>, String> {
        let mut steps: Vec<_> = packets.into_iter().map(Exchange::Send).collect();
        steps.push(Exchange::Receive);
        let answers = self.try_run(async move |mut host| host.exchange(&steps).await)?;
        Ok(answers[0].clone().map(Result::unwrap))
    }

    fn findings(&self, kind: FindingKind) -> usize {
        self.chip.findings().iter().filter(|finding| finding.kind == kind).count()
    }
}

fn token(pid: TokenPid, endpoint: u8) -> Vec<u8> {
    Packet::Token { pid, address: 0, endpoint }.to_bytes()
}

fn data(pid: DataPid, data: &[u8]) -> Vec<u8> {
    Packet::Data { pid, data: data.to_vec() }.to_bytes()
}
