//! What the tests of an AVRxt chip share: an ATtiny1614 on a test bench, or an
//! ATtiny1627 for what is different on the tinyAVR 2-series and an ATtiny3227
//! for what is on its chips of 32 KB.
//!
//! Its parameters are typical and it starts at once, so it runs at 20 MHz / 6
//! until its program changes that.

use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};

use microsim_asm::avr_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, ComponentId, Fault};
use microsim_loader::{EM_AVR, elf_parse};

use super::chip::{Config, Standalone};
use super::errata::Erratum;
use crate::{attiny1614, attiny1627, attiny3227};

/// The most cycles that a test program runs.
pub const MAX_CYCLES: u64 = 1_000_000;

/// A program for the ATtiny1627 that sleeps in idle mode, so that no
/// instruction takes the time past the cycle that a test runs to.
pub const SLEEPER: &[u8] =
    avr_asm!(mcu = "attiny1627", "ldi r16, 1\n sts 0x50, r16\n sleep\n rjmp .-2");

/// An ATtiny1614 as it is shipped, but for starting at once.
pub fn config() -> Config {
    Config::new(attiny1614::device()).params(Param::Typical).skip_start_up()
}

/// The same of an ATtiny1627.
pub fn config_two() -> Config {
    Config::new(attiny1627::device()).params(Param::Typical).skip_start_up()
}

/// The same of an ATtiny3227.
pub fn config_of_32_kb() -> Config {
    Config::new(attiny3227::device()).params(Param::Typical).skip_start_up()
}

/// A chip on a test bench, which drives its pins.
pub struct Bench {
    pub mcu: Standalone,
    bench: ComponentId,
    /// The bench's drivers, by the pin that each is on.
    drivers: BTreeMap<String, DriverId>,
}

impl Deref for Bench {
    type Target = Standalone;

    fn deref(&self) -> &Standalone {
        &self.mcu
    }
}

impl DerefMut for Bench {
    fn deref_mut(&mut self) -> &mut Standalone {
        &mut self.mcu
    }
}

impl Bench {
    /// The chip of `config` with the program `elf`.
    pub fn with(config: Config, elf: &[u8]) -> Bench {
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&elf_parse(elf, EM_AVR).unwrap()).unwrap();
        let bench = mcu.sim.component_add("bench", None);
        let rails = mcu.rails;
        mcu.sim.rails_set(bench, rails);
        Bench { mcu, bench, drivers: BTreeMap::new() }
    }

    /// The chip of [`config`] with the program `elf`.
    pub fn new(elf: &[u8]) -> Bench {
        Bench::with(config(), elf)
    }

    /// The chip of [`config_two`] with the program `elf`.
    pub fn two(elf: &[u8]) -> Bench {
        Bench::with(config_two(), elf)
    }

    /// The chip of [`config`] with the program `elf`, whose silicon does not
    /// have `erratum`.
    pub fn without(erratum: Erratum, elf: &[u8]) -> Bench {
        Bench::with(config().without(erratum), elf)
    }

    /// The bench's driver on the pin `name`.
    pub fn driver(&mut self, name: &str) -> DriverId {
        if let Some(&driver) = self.drivers.get(name) {
            return driver;
        }
        let (net, bench) = (self.pad(name).unwrap(), self.bench);
        let driver = self.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        self.drivers.insert(name.to_owned(), driver);
        driver
    }

    /// Drive the pin `name` from now on.
    pub fn pin(&mut self, name: &str, drive: Drive) {
        let driver = self.driver(name);
        self.drive(driver, drive);
    }

    /// Drive the pin `name` from the clock's edge `cycle` on.
    pub fn pin_at(&mut self, name: &str, drive: Drive, cycle: u64) {
        let time = self.time_of_cycle(cycle);
        self.pin_from(name, drive, time);
    }

    /// Drive the pin `name` from `time` on.
    pub fn pin_from(&mut self, name: &str, drive: Drive, time: Time) {
        let driver = self.driver(name);
        self.driver_schedule(driver, drive, time);
    }

    /// The level of the pin `name`.
    pub fn level(&self, name: &str) -> Level {
        self.nets().level(self.pad(name).unwrap())
    }

    /// When the pin `name` last changed.
    pub fn changed(&self, name: &str) -> Time {
        self.nets().history(self.pad(name).unwrap()).last().unwrap().0
    }

    /// Run for `cycles` more, also if the chip sleeps.
    #[track_caller]
    pub fn run_for(&mut self, cycles: u64) {
        self.run_to(self.cycles() + cycles);
    }

    /// Run until the program idles for good. The cycles that it took.
    #[track_caller]
    pub fn halt(&mut self) -> u64 {
        assert_eq!(self.run(MAX_CYCLES), Ok(Stop::Halted));
        self.cycles()
    }

    /// Run until the cycle `cycle`, also if the chip sleeps.
    #[track_caller]
    pub fn run_to(&mut self, cycle: u64) {
        let time = self.time_of_cycle(cycle);
        assert_eq!(self.advance_to(time), Ok(Stop::Deadline));
    }

    /// The fault that the program stops with.
    #[track_caller]
    pub fn fault(&mut self) -> ComponentFault {
        of_u1(self.run(MAX_CYCLES).unwrap_err())
    }

    /// The edges of the clock at which the pin `name` changed.
    pub fn edges(&self, name: &str) -> Vec<u64> {
        let clock = self.chip.clock();
        let history = self.nets().history(self.pad(name).unwrap());
        history[1..].iter().map(|&(time, _)| clock.edge_at_or_after(time)).collect()
    }

    /// The register r0 to r31 numbered `register`.
    pub fn r(&self, register: usize) -> u8 {
        self.cpu.cpu.r[register]
    }

    /// What the bus reads at `addr`.
    #[track_caller]
    pub fn get(&mut self, addr: u32) -> u8 {
        self.read(addr, Size::Byte).unwrap() as u8
    }

    /// Write `value` to `addr`, or the fault that it gives. CCP has no say.
    pub fn put(&mut self, addr: u32, value: u8) -> Result<(), ComponentFault> {
        self.write(addr, Size::Byte, value.into()).map_err(of_u1)
    }

    /// Make `writes`, one after the other.
    #[track_caller]
    pub fn set(&mut self, writes: &[(u32, u8)]) {
        for &(addr, value) in writes {
            self.put(addr, value).unwrap();
        }
    }

    /// The 16-bit register at `addr`, its low byte first.
    #[track_caller]
    pub fn get_word(&mut self, addr: u32) -> u16 {
        u16::from_le_bytes([self.get(addr), self.get(addr + 1)])
    }

    /// Write `value` to the 16-bit register at `addr`, its low byte first.
    #[track_caller]
    pub fn put_word(&mut self, addr: u32, value: u16) {
        let [low, high] = value.to_le_bytes();
        self.set(&[(addr, low), (addr + 1, high)]);
    }

    /// The edges at which the pin `name` changed after the cycle `start`,
    /// counted from it.
    pub fn edges_after(&self, name: &str, start: u64) -> Vec<u64> {
        self.edges(name).into_iter().filter(|&at| at > start).map(|at| at - start).collect()
    }

    /// Whether the chip sleeps.
    pub fn sleeps(&self) -> bool {
        self.cpu.cpu.sleeping
    }
}

/// A voltage at a pin.
pub fn volts(volts: f64) -> Drive {
    Drive::Voltage(Voltage::from_uv((volts * 1e6).round() as i64))
}

/// The fault of U1, the chip under test, that `fault` is.
#[track_caller]
pub fn of_u1(fault: Fault) -> ComponentFault {
    let Fault::Component { component, fault } = fault else { panic!("not U1's: {fault}") };
    assert_eq!(component.reference, "U1");
    fault
}

/// Whether `fault` is one of the peripheral `peripheral` whose text has `text`
/// in it.
#[track_caller]
pub fn assert_fault(fault: &ComponentFault, peripheral: &str, text: &str) {
    let ComponentFault::Peripheral { peripheral: found, .. } = fault else { panic!("{fault}") };
    assert_eq!(found, peripheral, "{fault}");
    assert!(fault.to_string().contains(text), "{fault}");
}
