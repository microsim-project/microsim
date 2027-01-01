//! Tests of SAI1 on a whole STM32U545, with the other side of the bus from
//! [`microsim_proto::i2s`].
//!
//! Block A is on PA8 (SCK), PA9 (FS), PA10 (SD) and PA3 (MCLK), and block B on
//! PB3, PB6, PB5 and PB4, with AF13 (DS14216 rev 5 tables 28 and 29). The
//! kernel clock is the HSI16, and PCLK2 is 4 MHz, as after a reset. SCK is 1
//! MHz where a test does not say otherwise. The tests read and write registers
//! as a debugger would.

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Builder, State, Time};
use microsim_core::{Fault, FindingKind};
use microsim_proto::i2s::testing::Controller;
use microsim_proto::i2s::{self, Edge, Labels, Receiver, Requirements, Slot, Sync, Transmitter};

use super::*;
use crate::octospi::tests::{finding, what};
use crate::rcc::u5::hse_tests::with_clock;
use crate::rcc::u5::kernels::tests::hsi16_start;
use crate::rcc::u5::reg as rcc;
use crate::rcc::u5::tests::{of, pass, read, write};
use crate::stm32u545::{Config, Param, Standalone};
use crate::testing::spurs_refuse;
use crate::{stm32u585, stm32u595};

mod clocks;
mod controller;
mod dac;
mod external;
mod flags;
mod registers;
mod target;

const SAI1: u32 = 0x4001_5400;
const GPIOA: u32 = 0x4202_0000;

/// RCC_APB2ENR with SAI1's enable (RM0456 rev 7 section 11.8.35).
const APB2ENR: u32 = 0xA4;
const SAI1EN: u32 = 1 << 21;
const SAI2EN: u32 = 1 << 22;

const A: usize = 0;
const B: usize = 1;
/// The blocks of SAI2.
const A2: usize = 2;
const B2: usize = 3;

/// An SCK of 1 MHz from the HSI16.
const MHZ: u32 = NODIV | 16 << 20;
/// Data of 16 bits.
const BITS_16: u32 = 0b100 << 5;
/// What the tests have SAI_xCR1 at for a master that sends I2S: the lines
/// change as SCK falls.
const SENDS: u32 = MHZ | BITS_16 | CKSTR;
const RECEIVES: u32 = SENDS | RECEIVE;
/// I2S with 16 bits to a slot: FS is low for the left, one bit early.
const I2S: u32 = FSOFF | FSDEF | 15 << 8 | 31;
/// Two slots, both active.
const STEREO: u32 = 0b11 << 16 | 1 << 8;
/// PCM with a frame of one slot of 16 bits after an FS of one bit.
const PCM: u32 = FSOFF | FSPOL | 15;
const MONAURAL: u32 = 1 << 16;

/// A part on the bus without requirements on its inputs.
const NO_REQUIREMENTS: Requirements =
    Requirements { high: Time::ZERO, low: Time::ZERO, setup: Time::ZERO, hold: Time::ZERO };
static LABELS: Labels = Labels {
    sck: "part SCK",
    ws: "part WS",
    sd: "part SD",
    high: "part SCK high",
    low: "part SCK low",
    ws_setup: "part WS before SCK",
    ws_hold: "part WS after SCK",
    sd_setup: "part SD before SCK",
    sd_hold: "part SD after SCK",
};

struct Bench {
    mcu: Standalone,
    parts: u32,
}

/// The pads of MCLK, SCK, FS and SD of a block.
const PADS: [[&str; 4]; 4] = [
    ["PA3", "PA8", "PA9", "PA10"],
    ["PB4", "PB3", "PB6", "PB5"],
    ["PB14", "PB13", "PB12", "PB15"],
    ["PC11", "PC10", "PA15", "PC12"],
];

/// The chip, with SAI1 clocked and both blocks on their pins.
fn bench() -> Bench {
    bench_of(with_clock(4_000_000).0)
}

/// The same with the STM32U585, whose times are those of DS13086 rev 10.
fn larger() -> Bench {
    bench_of(of(Config::new(stm32u585::device()).params(Param::Typical).skip_start_up()))
}

/// The same with a chip of `line`.
fn bench_on(line: Line) -> Bench {
    match line {
        Line::U545 => bench(),
        Line::U585 => larger(),
        Line::U595 => {
            bench_of(of(Config::new(stm32u595::device()).params(Param::Typical).skip_start_up()))
        }
    }
}

/// The same for the chip `mcu`.
fn bench_of(mut mcu: Standalone) -> Bench {
    hsi16_start(&mut mcu);
    write(&mut mcu, rcc::CCIPR2, 0b100 << 5).unwrap();
    let ports = read(&mut mcu, rcc::AHB2ENR1);
    write(&mut mcu, rcc::AHB2ENR1, ports | 0b11).unwrap();
    write(&mut mcu, APB2ENR, SAI1EN).unwrap();
    let mut b = Bench { mcu, parts: 0 };
    b.pins_start(A).pins_start(B);
    b
}

/// The STM32U585 with SAI2 clocked and on its pins too, by DS13086 rev 10
/// tables 28 and 29 with AF13. Its kernel clock is the HSI16 as well.
fn both() -> Bench {
    let mut b = larger();
    let ccipr2 = read(&mut b.mcu, rcc::CCIPR2);
    write(&mut b.mcu, rcc::CCIPR2, ccipr2 | 0b100 << 8).unwrap();
    let ports = read(&mut b.mcu, rcc::AHB2ENR1);
    write(&mut b.mcu, rcc::AHB2ENR1, ports | 0b111).unwrap();
    write(&mut b.mcu, APB2ENR, SAI1EN | SAI2EN).unwrap();
    b.pins_start(A2).pins_start(B2);
    b
}

impl Bench {
    /// Put a block on its pins, with AF13.
    fn pins_start(&mut self, block: usize) -> &mut Self {
        for pad in PADS[block] {
            let port = GPIOA + 0x400 * u32::from(pad.as_bytes()[1] - b'A');
            let pin: u32 = pad[2..].parse().unwrap();
            let (afr, shift) = (port + 0x20 + pin / 8 * 4, pin % 8 * 4);
            let value = self.peek(afr) & !(0xF << shift) | 13 << shift;
            self.poke(afr, value);
            let value = self.peek(port) & !(0b11 << (2 * pin)) | 0b10 << (2 * pin);
            self.poke(port, value);
        }
        self
    }

    fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn peek(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn write(&mut self, block: usize, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(address(block, offset), Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, block: usize, offset: u32, value: u32) -> &mut Self {
        self.write(block, offset, value).unwrap();
        self
    }

    #[track_caller]
    fn get(&mut self, block: usize, offset: u32) -> u32 {
        self.peek(address(block, offset))
    }

    /// What the model refuses in writing `value` to a register.
    #[track_caller]
    fn refused(&mut self, block: usize, offset: u32, value: u32) -> String {
        what(self.write(block, offset, value).unwrap_err())
    }

    /// Set a block up, with SAIEN clear.
    #[track_caller]
    fn setup(&mut self, block: usize, cr1: u32, frcr: u32, slotr: u32) -> &mut Self {
        self.set(block, reg::CR1, cr1).set(block, reg::FRCR, frcr).set(block, reg::SLOTR, slotr)
    }

    /// Set SAIEN.
    #[track_caller]
    fn enable(&mut self, block: usize) -> &mut Self {
        let cr1 = self.get(block, reg::CR1);
        self.set(block, reg::CR1, cr1 | SAIEN)
    }

    /// Clear SAIEN.
    #[track_caller]
    fn disable(&mut self, block: usize) -> &mut Self {
        let cr1 = self.get(block, reg::CR1);
        self.set(block, reg::CR1, cr1 & !SAIEN)
    }

    fn is_enabled(&mut self, block: usize) -> bool {
        self.get(block, reg::CR1) & SAIEN != 0
    }

    /// Put samples into the FIFO of a block.
    #[track_caller]
    fn fill(&mut self, block: usize, samples: &[u32]) -> &mut Self {
        for &sample in samples {
            self.set(block, reg::DR, sample);
        }
        self
    }

    /// Take `count` samples from the FIFO of a block.
    #[track_caller]
    fn take(&mut self, block: usize, count: usize) -> Vec<u32> {
        (0..count).map(|_| self.get(block, reg::DR)).collect()
    }

    /// The flags of a block, without FLVL.
    fn flags(&mut self, block: usize) -> u32 {
        self.get(block, reg::SR) & 0xFFFF
    }

    /// FLVL of a block.
    fn level(&mut self, block: usize) -> u32 {
        self.get(block, reg::SR) >> 16
    }

    /// Let `us` microseconds pass.
    #[track_caller]
    fn pass(&mut self, us: u64) -> &mut Self {
        pass(&mut self.mcu, Time::from_us(us));
        self
    }

    /// The finding that stops the run within `us` microseconds.
    #[track_caller]
    fn stops(&mut self, us: u64) -> (FindingKind, String) {
        let until = self.mcu.now() + Time::from_us(us);
        finding(self.mcu.advance_to(until).unwrap_err())
    }

    fn pins(&self, block: usize) -> i2s::Pins {
        let [_, sck, ws, sd] = PADS[block].map(|pad| self.mcu.pad(pad).unwrap());
        i2s::Pins { sck, ws, sd }
    }

    /// A component for a part on the bus.
    fn part(&mut self) -> Builder<'_> {
        self.parts += 1;
        let rails = self.mcu.rails;
        self.mcu.sim.component_build(format!("U{}", 10 + self.parts), None).on(rails)
    }

    /// What a part on the bus of `block` receives.
    fn listener(&mut self, block: usize, format: i2s::Format) -> State<Vec<Slot>> {
        let pins = self.pins(block);
        let mut part = self.part();
        let mut receiver = Receiver::new(&part, pins, format, NO_REQUIREMENTS, &LABELS);
        let heard = part.state(Vec::new());
        let mut kept = heard.clone();
        part.spawn(move |_| async move {
            loop {
                let slot = receiver.slot().await;
                kept.with(|heard| heard.push(slot));
            }
        });
        heard
    }

    /// What a listener has heard: the slots with their samples.
    fn values(&mut self, heard: &State<Vec<Slot>>) -> Vec<(u32, u32)> {
        let value = |slot: &Slot| (slot.index, slot.value);
        self.mcu.sim.with_state(heard, |heard| heard.iter().map(value).collect())
    }

    /// Have the net `to` follow the net `from`.
    fn wire(&mut self, from: NetId, to: NetId) {
        let mut part = self.part();
        let driver = part.driver_add(to, Electrical::PLACEHOLDER);
        part.spawn(move |cx| async move {
            loop {
                let changed = cx.changed(from);
                let drive = match cx.level(from) {
                    Level::High => Drive::High,
                    Level::Low => Drive::Low,
                    Level::Floating => Drive::HighZ,
                    _ => Drive::Unknown,
                };
                cx.drive(driver, drive);
                changed.await;
            }
        });
    }

    /// A part on the bus of `block` that sends `frames`, and then silence.
    fn speaker(&mut self, block: usize, format: i2s::Format, frames: Vec<Vec<u32>>) {
        let pins = self.pins(block);
        let mut part = self.part();
        let mut transmitter = Transmitter::new(
            &mut part,
            pins,
            format,
            Time::from_ns(20),
            NO_REQUIREMENTS,
            &LABELS,
            Electrical::PLACEHOLDER,
        )
        .with_zeros();
        part.spawn(move |_| async move {
            for frame in frames {
                let samples: Vec<_> = frame.into_iter().map(Some).collect();
                transmitter.frame(&samples).await;
            }
            loop {
                transmitter.frame(&[]).await;
            }
        });
    }

    /// A controller on the bus of `block` that does `acts`, and then keeps its
    /// clock still.
    fn controller<F: Future<Output = ()> + Send + 'static>(
        &mut self,
        block: usize,
        format: i2s::Format,
        acts: impl FnOnce(Controller) -> F + Send + 'static,
    ) {
        let pins = self.pins(block);
        let mut part = self.part();
        let controller =
            Controller { half: Time::from_ns(500), ..Controller::on(&mut part, pins, format) };
        part.spawn(move |_| acts(controller));
    }

    /// The times at which a pad changed after `from`, and its levels.
    fn edges(&self, pad: &str, from: Time) -> Vec<(Time, Level)> {
        let net = self.mcu.pad(pad).unwrap();
        self.mcu
            .nets()
            .changes_in(net, from..self.mcu.now())
            .map(|change| (change.time, change.to))
            .collect()
    }

    /// The time between two rising edges of a pad, over those in the next `us`
    /// microseconds.
    fn period(&mut self, pad: &str, us: u64) -> Time {
        let from = self.mcu.now();
        self.pass(us);
        let rises: Vec<_> = self.edges(pad, from);
        let rises: Vec<_> = rises.iter().filter(|edge| edge.1 == Level::High).collect();
        let periods = rises.len() as u64 - 1;
        Time::from_ps((rises[rises.len() - 1].0 - rises[0].0).as_ps() / periods)
    }

    fn pad_level(&self, pad: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pad).unwrap())
    }

    fn interrupt(&mut self) -> bool {
        self.interrupts()[0]
    }

    /// The interrupts of SAI1 and SAI2: RM0456 rev 7 table 186.
    fn interrupts(&mut self) -> [bool; 2] {
        let pending = self.mcu.chip.io.interrupts(self.mcu.cycles());
        [90, 91].map(|irq| pending.contains(irq))
    }
}

fn address(block: usize, offset: u32) -> u32 {
    let (sai, block) = (block as u32 / 2, block as u32 % 2);
    SAI1 + 0x400 * sai + offset + block * reg::BLOCK
}
