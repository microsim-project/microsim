//! Tests of the DCMI and the PSSI on a whole STM32U545, with the camera and the
//! other side of the parallel bus played at the pins.
//!
//! The chip is the STM32U545VET, whose pins have the alternate functions of
//! DS14216 rev 5 tables 28 and 29. No package has D13 together with the other
//! data lines, so the tests drive and read that one inside the chip. HCLK is 4
//! MHz, as after a reset, and the clock from outside 1 MHz. The tests read and
//! write registers as a debugger would.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{Fault, FindingKind};

use super::*;
use crate::adc::u5::tests::with_vref;
use crate::octospi::tests::{finding, what};
use crate::rcc::u5::reg as rcc;
use crate::rcc::u5::tests::{of, pass, read, write};
use crate::stm32u545::{Config, Param, Standalone};
use crate::u5;

mod camera;
mod codes;
mod link;
mod registers;

const DCMI: u32 = 0x4202_C000;
const PSSI: u32 = 0x4202_C400;
const GPIOA: u32 = 0x4202_0000;
/// DCMI_PSSIEN in RCC_AHB2ENR1 and DCMI_PSSIRST in RCC_AHB2RSTR1 (RM0456 rev 7
/// sections 11.8.30 and 11.8.20).
const CLOCK: u32 = 1 << 12;
const AHB2RSTR1: u32 = 0x64;
/// RM0456 rev 7 table 186.
const IRQ: u32 = 119;

/// The data lines, with their alternate functions.
const DATA_PADS: [(&str, u32); 16] = [
    ("PA9", 5),
    ("PA10", 5),
    ("PC8", 10),
    ("PC9", 4),
    ("PC11", 10),
    ("PB6", 10),
    ("PB8", 10),
    ("PB9", 10),
    ("PC10", 10),
    ("PC12", 10),
    ("PB5", 10),
    ("PD2", 10),
    ("PB4", 10),
    ("", 0),
    ("PA5", 4),
    ("PC5", 4),
];
const CLOCK_PAD: (&str, u32) = ("PA6", 4);
const HSYNC_PAD: (&str, u32) = ("PA4", 10);
const VSYNC_PAD: (&str, u32) = ("PB7", 10);

/// Half a period of the clock from outside.
const HALF: Time = Time::from_ns(500);

/// A line that the other side drives.
#[derive(Clone, Copy, Debug)]
enum Line {
    /// PIXCLK or PDCK, HSYNC or DE, and VSYNC or RDY.
    Clock,
    Hsync,
    Vsync,
    Data(usize),
}

struct Bench {
    mcu: Standalone,
    /// The data lines, then the others in their order, and D13 of the PSSI.
    drivers: [DriverId; 20],
}

/// The chip, with both interfaces clocked and the pins at their alternate
/// functions. The other side drives the clock low, and nothing else.
fn bench() -> Bench {
    bench_of(with_vref())
}

/// The STM32U585 with the same pins, whose times are those of DS13086 rev 10.
fn u585() -> Config {
    let part = Box::leak(Box::new(crate::stm32u585::part("STM32U585VIT").unwrap()));
    Config::new(part).params(Param::Typical).skip_start_up()
}

/// Such a chip of `line`.
fn config_of(line: u5::Line) -> Config {
    match line {
        u5::Line::U545 => with_vref(),
        u5::Line::U585 => u585(),
        u5::Line::U595 => {
            let part = Box::leak(Box::new(crate::stm32u595::part("STM32U595VJT").unwrap()));
            Config::new(part).params(Param::Typical).skip_start_up()
        }
    }
}

/// The same board for the chip of `config`.
fn bench_of(config: Config) -> Bench {
    let mut mcu = of(config);
    let ports = read(&mut mcu, rcc::AHB2ENR1);
    write(&mut mcu, rcc::AHB2ENR1, ports | 0b1111 | CLOCK).unwrap();
    let pads = DATA_PADS.into_iter().chain([CLOCK_PAD, HSYNC_PAD, VSYNC_PAD]);
    let mut nets: Vec<_> = pads.map(|(pad, af)| pin_start(&mut mcu, pad, af)).collect();
    nets.push(mcu.nets().find("PSSI_D13_IN").unwrap());
    let rails = mcu.rails;
    let mut part = mcu.sim.component_build("U2", None).on(rails);
    let drivers = std::array::from_fn(|n| part.driver_add(nets[n], Electrical::PLACEHOLDER));
    drop(part);
    let mut b = Bench { mcu, drivers };
    b.drive(Line::Clock, false).pass(HALF);
    b
}

/// Put a pad at its alternate function, without a pull, and return its net.
fn pin_start(mcu: &mut Standalone, pad: &str, af: u32) -> NetId {
    if pad.is_empty() {
        return mcu.nets().find("DCMI_D13").unwrap();
    }
    let (port, pin) = pad[1..].split_at(1);
    let port = GPIOA + 0x400 * u32::from(port.as_bytes()[0] - b'A');
    let pin: u32 = pin.parse().unwrap();
    let mut modify = |addr: u32, mask: u32, value: u32| {
        let old = mcu.read(addr, Size::Word).unwrap();
        mcu.write(addr, Size::Word, old & !mask | value).unwrap();
    };
    let shift = pin % 8 * 4;
    modify(port + 0x20 + pin / 8 * 4, 0xF << shift, af << shift);
    modify(port + 0x0C, 0b11 << (2 * pin), 0);
    modify(port, 0b11 << (2 * pin), 0b10 << (2 * pin));
    mcu.pad(pad).unwrap()
}

impl Bench {
    fn driver(&self, line: Line) -> DriverId {
        let index = match line {
            Line::Data(bit) => bit,
            Line::Clock => 16,
            Line::Hsync => 17,
            Line::Vsync => 18,
        };
        self.drivers[index]
    }

    fn drive(&mut self, line: Line, high: bool) -> &mut Self {
        self.put_drive(line, if high { Drive::High } else { Drive::Low })
    }

    fn put_drive(&mut self, line: Line, drive: Drive) -> &mut Self {
        self.mcu.sim.drive(self.driver(line), drive);
        if let Line::Data(13) = line {
            self.mcu.sim.drive(self.drivers[19], drive);
        }
        self
    }

    fn schedule(&mut self, line: Line, drive: Drive, time: Time) {
        self.mcu.sim.driver_schedule(self.driver(line), drive, time);
    }

    /// Put `value` on the lowest `lines` data lines.
    fn data_drive(&mut self, value: u32, lines: usize) -> &mut Self {
        for bit in 0..lines {
            self.drive(Line::Data(bit), value >> bit & 1 != 0);
        }
        self
    }

    #[track_caller]
    fn pass(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    /// The finding that stops the run within `time`.
    #[track_caller]
    fn stops(&mut self, time: Time) -> (FindingKind, String) {
        let until = self.mcu.now() + time;
        finding(self.mcu.advance_to(until).unwrap_err())
    }

    /// What a peripheral's function refuses within `time`.
    #[track_caller]
    fn faults(&mut self, time: Time) -> String {
        let until = self.mcu.now() + time;
        what(self.mcu.advance_to(until).unwrap_err())
    }

    fn write(&mut self, addr: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(addr, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.write(addr, value).unwrap();
        self
    }

    #[track_caller]
    fn get(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    /// What the model refuses in writing `value` to a register.
    #[track_caller]
    fn refused(&mut self, addr: u32, value: u32) -> String {
        what(self.write(addr, value).unwrap_err())
    }

    fn interrupt(&mut self) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).contains(IRQ)
    }

    /// The level of the pad that an interface has put out.
    fn pad(&self, pad: &str) -> Level {
        let nets = self.mcu.nets();
        let inside = || nets.find("PSSI_D13").unwrap();
        nets.level(self.mcu.pad(pad).unwrap_or_else(|_| inside()))
    }

    /// The times at which a pad changed since `from`, with its levels.
    fn edges(&self, pad: &str, from: Time) -> Vec<(Time, Level)> {
        let net = self.mcu.pad(pad).unwrap();
        let changes = self.mcu.nets().changes_in(net, from..=self.mcu.now());
        changes.map(|change| (change.time, change.to)).collect()
    }

    // ---- a camera, for a DCMI with PCKPOL, HSPOL and VSPOL set ----

    /// A period of PIXCLK, whose rising edge reads the lines. They change as it
    /// falls.
    #[track_caller]
    fn pixel(&mut self, vsync: bool, hsync: bool, value: u32) -> &mut Self {
        self.drive(Line::Clock, false).drive(Line::Vsync, vsync).drive(Line::Hsync, hsync);
        self.data_drive(value, 14).pass(HALF);
        self.drive(Line::Clock, true).pass(HALF)
    }

    /// The blanking between two frames.
    #[track_caller]
    fn blank(&mut self) -> &mut Self {
        self.pixel(true, true, 0).pixel(true, true, 0).pixel(false, true, 0)
    }

    /// A line, with the blanking after it.
    #[track_caller]
    fn line(&mut self, pixels: &[u32]) -> &mut Self {
        for &pixel in pixels {
            self.pixel(false, false, pixel);
        }
        self.pixel(false, true, 0xEE).pixel(false, true, 0xEE)
    }

    /// The bytes of a stream, without HSYNC and VSYNC.
    #[track_caller]
    fn bytes(&mut self, bytes: &[u32]) -> &mut Self {
        for &byte in bytes {
            self.pixel(false, false, byte);
        }
        self
    }

    /// Take the words that the DCMI's FIFO has.
    fn words(&mut self) -> Vec<u32> {
        let mut words = Vec::new();
        while self.get(DCMI + reg::SR) & FNE != 0 {
            words.push(self.get(DCMI + reg::DR));
        }
        words
    }

    /// DCMI_RIS, and clear it.
    fn flags(&mut self) -> u32 {
        let flags = self.get(DCMI + reg::RIS);
        self.set(DCMI + reg::ICR, flags);
        flags
    }

    fn captures(&mut self) -> bool {
        self.get(DCMI + reg::CR) & CAPTURE != 0
    }
}

/// DCMI_CR for the camera above.
const CAMERA: u32 = ENABLE | VSPOL | HSPOL | PCKPOL;
