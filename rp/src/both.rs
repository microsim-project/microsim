//! A chip of either kind, for the tests of what both have.
//!
//! A test takes the [`Kind`] of its chip, and [`on_both`](crate::both::on_both)
//! makes a test of it for each.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{NetId, Nets};
use microsim_core::{Component, ComponentFault, Fault};

use crate::resets;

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

    /// The chip with a boot ROM in which its cores sleep.
    pub(crate) fn chip(self) -> Chip {
        // The stack, the reset vector 0x100, and there wfi and a branch back to
        // it.
        let mut rom = vec![0; self.pick(0x4000, 0x8000)];
        rom[..4].copy_from_slice(&0x2004_2000u32.to_le_bytes());
        rom[4..8].copy_from_slice(&0x0000_0101u32.to_le_bytes());
        rom[0x100..0x104].copy_from_slice(&[0x30, 0xBF, 0xFD, 0xE7]);
        match self {
            #[cfg(feature = "rp2040")]
            Kind::Rp2040 => {
                let config = crate::tests::config(&rom);
                Chip::Rp2040(microsim_arm::mcu::Standalone::new(config).unwrap().into())
            }
            #[cfg(feature = "rp2350")]
            Kind::Rp2350 => {
                use crate::rp2350::{Config, Param, Standalone, device};
                let config = Config::new(device(), &rom).part("RP2350A").params(Param::Typical);
                Chip::Rp2350(Standalone::new(config).unwrap().into())
            }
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
