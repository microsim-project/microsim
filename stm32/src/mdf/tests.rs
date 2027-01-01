//! Tests of ADF1 and MDF1 on a whole STM32U545, with digital microphones and
//! other modulators that send given bits.
//!
//! The ADF has all that it shares with the MDF tested, and `motor` and
//! `interleaved` what the MDF has more.
//!
//! CCK0 is on PB3, CCK1 on PC10 and SDI0 on PB4, with AF3 (DS14216 rev 5 tables
//! 28 and 29). The kernel clock is MSIK at 4 MHz where a test does not say
//! otherwise. The tests read and write registers as a debugger would.

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Wave};
use microsim_core::sim::{Builder, Time};
use microsim_core::{Fault, FindingKind};

use super::*;
use crate::octospi::tests::{finding, what};
use crate::rcc::u5::hse_tests::with_clock;
use crate::rcc::u5::reg as rcc;
use crate::rcc::u5::tests::{of, pass, read, write};
use crate::stm32u545::{Config, Param, Standalone};
use crate::testing::spurs_refuse;
use crate::u5::Line;
use crate::{stm32u585, stm32u595};

mod acquisition;
mod clocks;
mod inputs;
mod interleaved;
mod microphones;
mod motor;
mod registers;
mod samples;
mod sound;

const ADF1: u32 = 0x4602_4000;
const GPIOA: u32 = 0x4202_0000;
const GPIOB: u32 = 0x4202_0400;
const GPIOC: u32 = 0x4202_0800;
/// ADF1EN in RCC_AHB3ENR (RM0456 rev 7 section 11.8.31), and ADF1RST at the
/// same place.
const ADF1EN: u32 = 1 << 10;
const AHB3RSTR: u32 = 0x6C;
/// ADF1SEL in RCC_CCIPR3.
const MSIK: u32 = 0b100 << 16;

/// CCK0 at half of the processing clock.
const HALF: u32 = CCK0DIR | CCK0EN | CKGDEN | 1 << 16;
/// CCK0 at a quarter of it.
const QUARTER: u32 = CCK0DIR | CCK0EN | CKGDEN | 3 << 16;
/// SITF0 in the LF_MASTER SPI mode, and in the normal one.
const LF: u32 = 0x1F << 8 | serial::SITFEN;
const SPI: u32 = LF | 1 << 4;
/// A Sinc5 that decimates by 8, with a gain of 0 dB.
const SINC5: u32 = 7 << 8 | 5 << 4;
const SINC4: u32 = 7 << 8 | 4 << 4;
/// Neither the reshape nor the high-pass filter.
const BARE: u32 = filter::RSFLTBYP | filter::HPFBYP;
/// What a Sinc5 that decimates by 8 gives for a constant 1.
const FULL: i32 = 8 * 8 * 8 * 8 * 8;

/// The time that the microphone takes from an edge of its clock to its bit.
const DELAY: Time = Time::from_ns(50);

struct Bench {
    mcu: Standalone,
    /// The peripheral that the offsets of registers are for.
    base: u32,
    parts: u32,
}

/// The chip, with ADF1 clocked by `source` and on its pins.
fn bench_on(source: u32) -> Bench {
    bench_of(with_clock(4_000_000).0, source)
}

/// The STM32U585, whose times are those of DS13086 rev 10.
fn u585() -> Config {
    Config::new(stm32u585::device()).params(Param::Typical).skip_start_up()
}

/// The STM32U595, whose times are those of DS13633 rev 3.
fn u595() -> Config {
    Config::new(stm32u595::device()).params(Param::Typical).skip_start_up()
}

/// The same for the chip `mcu`.
fn bench_of(mut mcu: Standalone, source: u32) -> Bench {
    write(&mut mcu, rcc::CCIPR3, source).unwrap();
    let ports = read(&mut mcu, rcc::AHB2ENR1);
    write(&mut mcu, rcc::AHB2ENR1, ports | 0b110).unwrap();
    let ahb3enr = read(&mut mcu, rcc::AHB3ENR);
    write(&mut mcu, rcc::AHB3ENR, ahb3enr | ADF1EN).unwrap();
    let mut b = Bench { mcu, base: ADF1, parts: 0 };
    for (port, pin) in [(GPIOB, 3), (GPIOB, 4), (GPIOC, 10)] {
        let (afr, shift) = (port + 0x20 + pin / 8 * 4, pin % 8 * 4);
        let value = b.peek(afr) & !(0xF << shift) | 3 << shift;
        b.poke(afr, value);
        let value = b.peek(port) & !(0b11 << (2 * pin)) | 0b10 << (2 * pin);
        b.poke(port, value);
    }
    b
}

/// The bench with PA15, which is line 15 of EXTI, as an input at `drive`.
fn with_trigger(mut b: Bench, drive: Drive) -> (Bench, DriverId) {
    let ports = read(&mut b.mcu, rcc::AHB2ENR1);
    write(&mut b.mcu, rcc::AHB2ENR1, ports | 1).unwrap();
    let moder = b.peek(GPIOA) & !(0b11 << 30);
    b.poke(GPIOA, moder);
    let trigger = b.driver("PA15");
    b.mcu.drive(trigger, drive);
    b.pass(1);
    (b, trigger)
}

fn bench() -> Bench {
    bench_on(MSIK)
}

/// The bench with a microphone that sends a constant 1 on both streams, and
/// with the clock generator and the interface on.
fn listening(ckgcr: u32, sitfcr: u32) -> Bench {
    let mut b = bench();
    b.microphone("PB3", |_| [true, true]);
    b.start(ckgcr, sitfcr);
    b
}

impl Bench {
    fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn peek(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(self.base + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    #[track_caller]
    fn get(&mut self, offset: u32) -> u32 {
        self.peek(self.base + offset)
    }

    /// What the model refuses in writing `value` to a register.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        what(self.write(offset, value).unwrap_err())
    }

    /// Start the clock generator and the interface.
    #[track_caller]
    fn start(&mut self, ckgcr: u32, sitfcr: u32) -> &mut Self {
        self.set(reg::CKGCR, ckgcr).pass(10).set(reg::SITFCR, sitfcr).pass(10)
    }

    /// Start the filter with its configuration, and with `cr`.
    #[track_caller]
    fn filter(&mut self, cicr: u32, rsfr: u32, cr: u32) -> &mut Self {
        self.set(reg::DFLTCICR, cicr).set(reg::DFLTRSFR, rsfr).set(reg::DFLTCR, cr | 1)
    }

    fn flags(&mut self) -> u32 {
        self.get(reg::DFLTISR)
    }

    fn is_running(&mut self) -> bool {
        self.get(reg::DFLTCR) & filter::DFLTRUN != 0
    }

    /// The next sample, which has to come within 10 ms.
    #[track_caller]
    fn sample(&mut self) -> i32 {
        for _ in 0..10_000 {
            if self.flags() & filter::RXNEF != 0 {
                return self.get(reg::DFLTDR) as i32 >> 8;
            }
            self.pass(1);
        }
        panic!("no sample came");
    }

    #[track_caller]
    fn samples(&mut self, count: usize) -> Vec<i32> {
        (0..count).map(|_| self.sample()).collect()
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

    fn part(&mut self) -> Builder<'_> {
        self.parts += 1;
        let rails = self.mcu.rails;
        self.mcu.sim.component_build(format!("U{}", 10 + self.parts), None).on(rails)
    }

    /// A driver from outside on a pad.
    fn driver(&mut self, pad: &str) -> DriverId {
        let net = self.mcu.pad(pad).unwrap();
        self.part().driver_add(net, Electrical::PLACEHOLDER)
    }

    /// Microphones on SDI0 with their clock on `cck`, of which one has a bit
    /// for each rising edge, and the other one for each falling one. `bits`
    /// gives both for the n-th period.
    fn microphone(&mut self, cck: &str, bits: impl Fn(u32) -> [bool; 2] + Send + 'static) {
        self.sender([cck, "PB4"], bits);
    }

    /// The same with its clock and its data on the two pads.
    fn sender(&mut self, pads: [&str; 2], bits: impl Fn(u32) -> [bool; 2] + Send + 'static) {
        let [cck, sdi] = pads.map(|pad| self.mcu.pad(pad).unwrap());
        let mut part = self.part();
        let driver = part.driver_add(sdi, Electrical::PLACEHOLDER);
        part.spawn(move |cx| async move {
            let drive = |is_high: bool| if is_high { Drive::High } else { Drive::Low };
            cx.drive(driver, drive(bits(0)[0]));
            let mut n = 0;
            loop {
                while cx.level(cck) != Level::High {
                    cx.changed(cck).await;
                }
                cx.delay(DELAY).await;
                cx.drive(driver, drive(bits(n)[1]));
                while cx.level(cck) != Level::Low {
                    cx.changed(cck).await;
                }
                cx.delay(DELAY).await;
                n += 1;
                cx.drive(driver, drive(bits(n)[0]));
            }
        });
    }

    fn pad_level(&self, pad: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pad).unwrap())
    }

    /// The times at which a pad changed since `from`, and its levels.
    fn edges(&self, pad: &str, from: Time) -> Vec<(Time, Level)> {
        let net = self.mcu.pad(pad).unwrap();
        let changes = self.mcu.nets().changes_in(net, from..self.mcu.now());
        changes.map(|change| (change.time, change.to)).collect()
    }

    fn interrupt(&mut self) -> bool {
        // RM0456 rev 7 table 186.
        self.mcu.chip.io.interrupts(self.mcu.cycles()).contains(112)
    }
}

/// The bits of a modulator of the first order for a signal, in parts of the
/// full scale.
fn modulated(signal: impl Fn(u32) -> f64, count: u32) -> Vec<bool> {
    let mut error = 0.0;
    let bits = (0..count).map(|n| {
        error += signal(n);
        let is_high = error >= 0.0;
        error -= if is_high { 1.0 } else { -1.0 };
        is_high
    });
    bits.collect()
}
