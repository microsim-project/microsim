//! Tests of the CAN controller against the PY32F07X Reference Manual V0.2
//! ("RM"), and its Chinese version V0.7 ("V0.7"), on [`crate::testing`]'s
//! bench, with a transceiver on PB8 and PB9 and another node on the bus.
//!
//! SYSCLK is the PLL's 48 MHz, and so is the controller's clock. The bus has
//! 500 kbit/s, so that a bit takes 2 µs.

use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_devices::can::CanNode;
use microsim_proto::can::{Id, transceiver};

use super::*;
use crate::py32f072::{Config, device};
use crate::testing::{Bench, HSE_PADS, RCC_APBENR1, RCC_CCIPR, RCC_CFGR, crystal_add};

mod errors;
mod filters;
mod modes;
mod receive;
mod registers;
mod send;
mod time;

const CAN: u32 = 0x4000_6400;
const RCC_CR: u32 = 0x4002_1000;
const RCC_ICSCR: u32 = 0x4002_1004;
const RCC_PLLCFGR: u32 = 0x4002_100C;
const RCC_APBRSTR1: u32 = 0x4002_102C;
const RCC_IOPENR: u32 = 0x4002_1034;
const FLASH_ACR: u32 = 0x4002_2000;
const GPIOB: u32 = 0x5000_0400;
/// CANEN in RCC_APBENR1, and CANRST in RCC_APBRSTR1.
const CANEN: u32 = 1 << 25;
const HSION: u32 = 1 << 8;
const HSEON: u32 = 1 << 16;
const PLLON: u32 = 1 << 24;
/// RCC_ICSCR with the HSI at 24 MHz by its factory's trim.
const ICSCR: u32 = 0x00FF_9080;
/// RM section 13.1.3.
const IRQ: u32 = 30;

/// 16 quanta of 125 ns, with the sample after 12.
const TIMING: u32 = 3 << 24 | 3 << 16 | 10;
const PRESCALER: u32 = 5;
const BIT: Time = Time::from_us(2);

struct Bus {
    b: Bench,
    node: Option<CanNode>,
    /// What disturbs the bus.
    noise: DriverId,
}

impl Bus {
    /// A chip with the clock of its CAN controller, which is set up for 500
    /// kbit/s, with every message let through, and in reset still.
    fn new() -> Bus {
        Bus::untouched().set_up()
    }

    fn set_up(mut self) -> Bus {
        let bus = &mut self;
        bus.set(reg::ACBTR, TIMING).set(reg::RLSSP, RLSSP_RESET | PRESCALER);
        bus.filter([0; 3], [u32::MAX; 3]);
        self
    }

    /// The same with the registers as after a reset.
    fn untouched() -> Bus {
        Bus::with(Some(500_000))
    }

    /// The same, with another node on the bus if it has a bit rate.
    fn with(other: Option<u64>) -> Bus {
        Bus::on(device(), other)
    }

    /// The same on `device`.
    fn on(device: &'static Description, other: Option<u64>) -> Bus {
        let mut b = Bench::with(Config::new(device), CAN).enable(RCC_APBENR1, CANEN);
        b.or(FLASH_ACR, 1);
        for (address, value) in [(RCC_ICSCR, ICSCR), (RCC_PLLCFGR, 0b10), (RCC_CR, HSION | PLLON)] {
            b.mcu.write(address, Size::Word, value).unwrap();
        }
        // PB8 and PB9 as CAN_RX and CAN_TX, AF4.
        b.or(RCC_IOPENR, 1 << 1);
        let moder = b.mcu.read(GPIOB, Size::Word).unwrap();
        b.mcu.write(GPIOB, Size::Word, moder & !(0xF << 16) | 0b1010 << 16).unwrap();
        b.mcu.write(GPIOB + 0x24, Size::Word, 0x44).unwrap();
        let pins = Pins { rx: b.mcu.pad("PB8").unwrap(), tx: b.mcu.pad("PB9").unwrap() };
        let mut u2 = b.mcu.sim.component_build("U2", None).on(b.mcu.rails);
        let net = u2.net_add("CAN");
        let pull_up = u2.driver_add(net, Electrical::PLACEHOLDER);
        u2.drive(pull_up, Drive::PullUp);
        transceiver(&mut u2, pins, net, Time::from_ns(200));
        let noise = u2.driver_add(net, Electrical::PLACEHOLDER);
        let node = other.map(|bit_rate| CanNode::new(&mut u2, net, bit_rate));
        let mut bus = Bus { b, node, noise };
        bus.wait(Time::from_ms(1));
        bus.b.or(RCC_CFGR, 0b010);
        bus.wait(Time::from_us(10));
        bus
    }

    /// The one of [`Bus::new`] once it takes part, with `mcr` in CAN_MCR.
    fn started(mcr: u32) -> Bus {
        let mut bus = Bus::new();
        bus.start(mcr);
        bus
    }

    /// The same with no other node on the bus, so that nobody acknowledges.
    fn alone(mcr: u32) -> Bus {
        let mut bus = Bus::with(None).set_up();
        bus.start(mcr);
        bus
    }

    /// Clear RESET, then set `mcr` as Puya's HAL does, and wait for 12 bits.
    fn start(&mut self, mcr: u32) {
        let old = self.get(reg::MCR) & !RESET;
        self.set(reg::MCR, old);
        self.or(mcr);
        self.bits(12);
    }

    fn wait(&mut self, span: Time) {
        self.try_wait(span).unwrap();
    }

    fn try_wait(&mut self, span: Time) -> Result<(), String> {
        let end = self.b.mcu.now() + span;
        self.b.mcu.advance_to(end).map(|_| ()).map_err(|fault| fault.to_string())
    }

    fn bits(&mut self, count: u64) {
        self.wait(BIT * count);
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.b.read(offset)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.b.set(offset, value);
        self
    }

    /// Set bits of CAN_MCR, reading it first.
    fn or(&mut self, bits: u32) -> &mut Self {
        let old = self.get(reg::MCR);
        self.set(reg::MCR, old | bits)
    }

    fn mcr(&mut self, bits: u32) -> u32 {
        self.get(reg::MCR) & bits
    }

    /// The flags that are set, which are then cleared.
    fn flags(&mut self) -> u32 {
        let flags = self.get(reg::IFR) & IFR_BITS;
        self.set(reg::IFR, flags);
        flags
    }

    fn filter(&mut self, code: [u32; 3], mask: [u32; 3]) {
        for (n, (code, mask)) in (0..).zip(code.into_iter().zip(mask)) {
            self.set(reg::ACFC + 4 * n, code).set(reg::ACFM + 4 * n, mask);
        }
    }

    /// Write a message to CAN_TBUF.
    fn load(&mut self, frame: &Frame, handle: u8) {
        let (id, format) = buffers::header(frame);
        self.set(reg::TBUF, id).set(reg::TBUF + llc::FORMAT, format);
        self.set(reg::TBUF + llc::TYPE, u32::from(handle) << 24);
        for (n, chunk) in (0..).zip(frame.bytes().chunks(4)) {
            let mut word = [0; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            self.set(reg::TBUF + llc::DATA + 4 * n, u32::from_le_bytes(word));
        }
    }

    /// Write a message to the PTB.
    fn load_primary(&mut self, frame: &Frame, handle: u8) {
        let old = self.get(reg::MCR);
        self.set(reg::MCR, old & !TBSEL);
        self.load(frame, handle);
    }

    /// Fill a slot of the STB.
    fn fill(&mut self, frame: &Frame, handle: u8) {
        self.or(TBSEL);
        self.load(frame, handle);
        self.or(TSNEXT);
    }

    /// Send a frame from the other node, and wait for it to arrive.
    fn sends(&mut self, frame: Frame) {
        self.queue(frame);
        self.bits(170);
    }

    fn other(&self) -> CanNode {
        self.node.clone().expect("another node is on the bus")
    }

    /// Have the other node send a frame.
    fn queue(&mut self, frame: Frame) {
        let node = self.other();
        let mut part = self.b.mcu.sim.component_build("the test's script", None);
        part.spawn(move |_| async move { node.send(frame).await });
    }

    /// The frames that the other node has received by now.
    fn arrived(&mut self) -> Vec<Frame> {
        let mut node = self.other();
        let mut part = self.b.mcu.sim.component_build("the test's script", None);
        let task = part.spawn(move |cx| async move {
            let mut frames = vec![];
            while let Some(frame) = cx.within(Time::from_ps(1), node.receive()).await {
                frames.push(frame);
            }
            frames
        });
        self.wait(Time::from_ps(1));
        self.b.mcu.sim.result_take(&task).unwrap()
    }

    /// Hold the bus dominant for some bits.
    fn disturb(&mut self, bits: u64) {
        self.b.mcu.sim.drive(self.noise, Drive::Low);
        self.bits(bits);
        self.b.mcu.sim.drive(self.noise, Drive::HighZ);
    }

    /// The message in CAN_RBUF, which is then released.
    fn unload(&mut self) -> Frame {
        let id = self.get(reg::RBUF);
        let format = self.get(reg::RBUF + llc::FORMAT);
        let id = match format & buffers::IDE {
            0 => Id::Standard((id >> 18) as u16),
            _ => Id::Extended(id),
        };
        let code = (format & 0xF) as u8;
        let frame = if format & buffers::RMF != 0 {
            Frame::remote(id, code)
        } else {
            let byte = |n| self.b.mcu.read(CAN + reg::RBUF + llc::DATA + n, Size::Byte).unwrap();
            let bytes: Vec<u8> = (0..code.min(8).into()).map(byte).map(|byte| byte as u8).collect();
            Frame::with_code(id, code, &bytes)
        };
        self.or(RREL);
        frame
    }
}

fn standard(id: u16, data: &[u8]) -> Frame {
    Frame::data(Id::Standard(id), data)
}
