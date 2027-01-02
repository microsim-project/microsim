//! A chip of either kind, for the tests of what both have.
//!
//! A test takes the [`Kind`] of its chip, and [`on_both`](crate::both::on_both)
//! makes a test of it for each.

use microsim_core::chip::oscillator::{self, Pins};
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Crystal, Drive, DriverId, Electrical, NetId, Nets, Rails};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Capacitance;
use microsim_core::{Component, ComponentFault, Fault, Finding};

use crate::resets;

/// wfi, and a branch back to it.
const SLEEP: [u8; 4] = [0x30, 0xBF, 0xFD, 0xE7];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    #[cfg(feature = "rp2040")]
    Rp2040,
    #[cfg(feature = "rp2350")]
    Rp2350,
}

/// A chip whose cores sleep, so that a test can look at registers at the cycle
/// it chooses.
pub(crate) enum Chip {
    #[cfg(feature = "rp2040")]
    Rp2040(Box<microsim_arm::mcu::Standalone>),
    #[cfg(feature = "rp2350")]
    Rp2350(Box<crate::rp2350::Standalone>),
}

/// Make a test for each chip of each function of `both`, and for the one chip
/// of those of `rp2040` and `rp2350`.
macro_rules! on_both {
    (
        both: [$($both:ident),* $(,)?],
        rp2040: [$($rp2040:ident),* $(,)?],
        rp2350: [$($rp2350:ident),* $(,)?] $(,)?
    ) => {
        #[cfg(feature = "rp2040")]
        mod rp2040 {
            $(#[test]
            fn $both() {
                super::$both($crate::both::Kind::Rp2040);
            })*
            $(#[test]
            fn $rp2040() {
                super::$rp2040($crate::both::Kind::Rp2040);
            })*
        }

        #[cfg(feature = "rp2350")]
        mod rp2350 {
            $(#[test]
            fn $both() {
                super::$both($crate::both::Kind::Rp2350);
            })*
            $(#[test]
            fn $rp2350() {
                super::$rp2350($crate::both::Kind::Rp2350);
            })*
        }
    };
}
pub(crate) use on_both;

impl Kind {
    pub(crate) fn is_rp2350(self) -> bool {
        match self {
            #[cfg(feature = "rp2040")]
            Kind::Rp2040 => false,
            #[cfg(feature = "rp2350")]
            Kind::Rp2350 => true,
        }
    }

    /// `rp2040` or `rp2350`, as the chip is.
    pub(crate) fn pick<T>(self, rp2040: T, rp2350: T) -> T {
        if self.is_rp2350() { rp2350 } else { rp2040 }
    }

    /// A boot ROM that runs `code`.
    fn rom(self, code: &[u8]) -> Vec<u8> {
        // The stack, and the reset vector 0x100.
        let mut rom = vec![0; self.pick(0x4000, 0x8000)];
        rom[..4].copy_from_slice(&0x2004_2000u32.to_le_bytes());
        rom[4..8].copy_from_slice(&0x0000_0101u32.to_le_bytes());
        rom[0x100..0x100 + code.len()].copy_from_slice(code);
        rom
    }

    /// The chip with a boot ROM in which its cores sleep.
    pub(crate) fn chip(self) -> Chip {
        self.chip_running(&SLEEP)
    }

    /// The chip with a boot ROM in which its cores run `code`.
    pub(crate) fn chip_running(self, code: &[u8]) -> Chip {
        match self {
            #[cfg(feature = "rp2040")]
            Kind::Rp2040 => {
                let config = crate::tests::config(&self.rom(code));
                Chip::Rp2040(microsim_arm::mcu::Standalone::new(config).unwrap().into())
            }
            #[cfg(feature = "rp2350")]
            Kind::Rp2350 => {
                let config = rp2350_config("RP2350A", &self.rom(code));
                Chip::Rp2350(crate::rp2350::Standalone::new(config).unwrap().into())
            }
        }
    }

    /// The same chip on a board with a driver on its pin `pad`, which drives it
    /// low.
    pub(crate) fn chip_driven(self, pad: &str) -> (Chip, DriverId) {
        match self {
            #[cfg(feature = "rp2040")]
            Kind::Rp2040 => {
                use microsim_arm::mcu::{Mcu, Standalone};
                let (mut sim, rails, net, host) = board();
                let chip = Mcu::builder("U1", crate::tests::config(&self.rom(&SLEEP)));
                let id = chip.pad(pad, net).rails(rails).build(&mut sim).unwrap();
                (Chip::Rp2040(Standalone { sim, id, rails }.into()), host)
            }
            #[cfg(feature = "rp2350")]
            Kind::Rp2350 => rp2350_driven("RP2350A", pad),
        }
    }

    /// The fault `fault` in the chip.
    pub(crate) fn fault(self, fault: ComponentFault) -> Fault {
        let value = Some(self.pick("RP2040", "RP2350A").into());
        Fault::Component { component: Component { reference: "U1".into(), value }, fault }
    }

    /// RESET of RESETS, and the bit in it of the peripheral called `name`.
    fn reset(self, name: &str) -> (u32, u32) {
        let (addr, bits) =
            self.pick((0x4000_C000, &resets::RP2040), (0x4002_0000, &resets::RP2350));
        (addr, bits.bit(name).expect("the reset controller has the peripheral"))
    }
}

/// A board's simulation and rails, and a net on it with a driver, which is low.
fn board() -> (Sim, Rails, NetId, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let net = sim.net_add("HOST");
    let mut host = sim.component_build("bench", None).on(rails);
    let host = host.driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(host, Drive::Low);
    (sim, rails, net, host)
}

/// The part `part` with the boot ROM `rom`.
#[cfg(feature = "rp2350")]
fn rp2350_config(part: &str, rom: &[u8]) -> crate::rp2350::Config {
    use crate::rp2350::{Config, Param, device};
    Config::new(device(), rom).part(part).params(Param::Typical)
}

/// The part `part` as [`Kind::chip_driven`] gives an RP2350A.
#[cfg(feature = "rp2350")]
fn rp2350_driven(part: &str, pad: &str) -> (Chip, DriverId) {
    use crate::rp2350::{Mcu, Standalone};
    let (mut sim, rails, net, host) = board();
    let chip = Mcu::builder("U1", rp2350_config(part, &Kind::Rp2350.rom(&SLEEP)));
    let id = chip.pad(pad, net).rails(rails).build(&mut sim).unwrap();
    (Chip::Rp2350(Standalone { sim, id, rails }.into()), host)
}

/// The code of a program from `thumb_asm!`, to put where a test wants it. It
/// must not depend on where it is.
pub(crate) fn code(elf: &[u8]) -> Vec<u8> {
    let segments = microsim_loader::elf_parse(elf, microsim_loader::EM_ARM).unwrap();
    let [segment] = &segments[..] else { panic!("the program is one segment") };
    segment.data.clone()
}

/// Do `$body` with the chip in `$chip`, whichever it is.
macro_rules! with {
    ($chip:expr, $inner:ident => $body:expr) => {
        match $chip {
            #[cfg(feature = "rp2040")]
            Chip::Rp2040($inner) => $body,
            #[cfg(feature = "rp2350")]
            Chip::Rp2350($inner) => $body,
        }
    };
}

impl Chip {
    /// An RP2040 of the silicon revision `name`, whose cores sleep.
    #[cfg(feature = "rp2040")]
    pub(crate) fn rp2040_of_revision(name: &str) -> Chip {
        let config = crate::tests::config(&Kind::Rp2040.rom(&SLEEP)).revision(name).unwrap();
        Chip::Rp2040(microsim_arm::mcu::Standalone::new(config).unwrap().into())
    }

    /// An RP2350B as [`Kind::chip_driven`] gives an RP2350A.
    #[cfg(feature = "rp2350")]
    pub(crate) fn rp2350b_driven(pad: &str) -> (Chip, DriverId) {
        rp2350_driven("RP2350B", pad)
    }

    pub(crate) fn kind(&self) -> Kind {
        match self {
            #[cfg(feature = "rp2040")]
            Chip::Rp2040(_) => Kind::Rp2040,
            #[cfg(feature = "rp2350")]
            Chip::Rp2350(_) => Kind::Rp2350,
        }
    }

    pub(crate) fn nets(&self) -> &Nets {
        with!(self, chip => chip.nets())
    }

    /// The simulation that the chip is in.
    pub(crate) fn sim(&mut self) -> &mut Sim {
        with!(self, chip => &mut chip.sim)
    }

    pub(crate) fn rails(&self) -> Rails {
        with!(self, chip => chip.rails)
    }

    pub(crate) fn now(&self) -> Time {
        with!(self, chip => chip.now())
    }

    /// Put `crystal` on the board as Y1, between XIN and XOUT, with load
    /// capacitors of 15 pF.
    pub(crate) fn crystal_add(&mut self, crystal: Crystal) {
        let [input, output] = ["XIN", "XOUT"].map(|pin| self.pad(pin));
        let pins = Pins { input, output, ground: self.rails().gnd };
        let mut y1 = self.sim().component_build("Y1", None);
        oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(15));
    }

    pub(crate) fn findings(&self) -> &[Finding] {
        with!(self, chip => chip.sim.findings())
    }

    /// Reset the chip by its pin.
    pub(crate) fn reset(&mut self) {
        with!(self, chip => chip.reset(Reset::External).unwrap());
    }

    pub(crate) fn pad(&self, name: &str) -> NetId {
        with!(self, chip => chip.pad(name).unwrap())
    }

    pub(crate) fn cycles(&self) -> u64 {
        with!(self, chip => chip.cycles())
    }

    /// The interrupts that the peripherals request at `cycle`, one bit each.
    pub(crate) fn interrupts(&self, cycle: u64) -> u64 {
        with!(self, chip => chip.chip.io.interrupts(cycle).low())
    }

    pub(crate) fn time_of_cycle(&self, cycle: u64) -> Time {
        with!(self, chip => chip.time_of_cycle(cycle))
    }

    /// Have a driver on the board drive as `drive` says at `time`.
    pub(crate) fn driver_schedule(&mut self, driver: DriverId, drive: Drive, time: Time) {
        with!(self, chip => chip.driver_schedule(driver, drive, time));
    }

    pub(crate) fn advance_to(&mut self, time: Time) -> Result<(), Fault> {
        with!(self, chip => chip.advance_to(time).map(|_| ()))
    }

    /// Run to `cycle`. A register read then reads what it was at that cycle.
    pub(crate) fn at(&mut self, cycle: u64) {
        self.advance_to(self.time_of_cycle(cycle)).unwrap();
        assert_eq!(self.cycles(), cycle, "the core sleeps");
    }

    pub(crate) fn read(&mut self, addr: u32, size: Size) -> Result<u32, Fault> {
        with!(self, chip => chip.read(addr, size))
    }

    pub(crate) fn write(&mut self, addr: u32, size: Size, value: u32) -> Result<(), Fault> {
        with!(self, chip => chip.write(addr, size, value))
    }

    /// Put the peripheral called `name` into reset.
    pub(crate) fn hold(&mut self, name: &str) {
        let (addr, bit) = self.kind().reset(name);
        self.write(addr + 0x2000, Size::Word, bit).unwrap();
    }

    /// Take the peripheral called `name` out of reset.
    pub(crate) fn release(&mut self, name: &str) {
        let (addr, bit) = self.kind().reset(name);
        self.write(addr + 0x3000, Size::Word, bit).unwrap();
    }
}
