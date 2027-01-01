//! The delay blocks of the STM32U5, a DLYBOSx for each OCTOSPI and a DLYBSDx
//! for each SDMMC: RM0456 rev 7 chapter 32.
//!
//! A block delays the clock that its peripheral samples what it receives with,
//! by SEL of its twelve unit delays. A unit delay is tinit + UNIT × t∆ (DS14216
//! rev 5 table 133). SEN stops the output and has the length sampler tell how
//! many units a period of the input clock spans: LNG has the level behind each
//! unit at a rising edge of the input. The peripheral says in [`Links`] when it
//! has a clock there that runs on, and finds the delay there.
//!
//! LNG\[0\] is the level behind the first unit, as figure 220 has it, and LNGF
//! is set at the first rising edge after a change of UNIT has gone through the
//! line. Without a clock it stays clear, as with SEN clear. UNIT and SEL ignore
//! a write with SEN clear, "register access to UNIT\[6:0\] and SEL\[3:0\]"
//! being "disabled" then (section 32.5.1).
// TODO: measure on hardware: a unit delay by UNIT, LNG by the frequency of the
// clock, and how long LNGF takes. No document has the last.
//!
//! SEL above 12 is a fault, and so is an access with the peripheral's clock
//! disabled in RCC.

use std::future::pending;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;

use crate::gate::Gate;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, instance_index,
};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const CFGR: u32 = 0x04;
}

pub const SEN: u32 = 1 << 1;
pub const DEN: u32 = 1 << 0;
pub const LNGF: u32 = 1 << 31;
pub const LNG: u32 = 0xFFF << 16;
pub const UNIT: u32 = 0x7F << 8;
pub const SEL: u32 = 0xF;

/// The unit delays of a block.
const UNITS: u32 = 12;

/// The registers, with the reset values of section 32.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "CFGR", offset: reg::CFGR, reset: Some(0) },
];

/// The clock at the input of a block, while it runs on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Input {
    /// One of its rising edges.
    pub edge: Time,
    /// Its period, and how long it is high of that.
    pub period: Time,
    pub high: Time,
}

/// What a block and its peripheral tell each other.
#[derive(Clone, Copy, Debug, Default)]
pub struct Link {
    /// The clock that the peripheral has at the input.
    pub input: Option<Input>,
    is_stopped: bool,
    delay: Time,
}

impl Link {
    /// How much later than the input the output is, or None while SEN stops it.
    pub fn delay(&self) -> Option<Time> {
        (!self.is_stopped).then_some(self.delay)
    }
}

/// The [`Link`]s of the blocks, for [`Shared`].
#[derive(Clone, Debug, Default)]
pub struct Links {
    /// By the number of the OCTOSPI or the SDMMC, from 0.
    pub octospis: [Link; 2],
    pub sdmmcs: [Link; 2],
}

/// Which of the [`Links`] is a block's.
#[derive(Clone, Copy, Debug)]
enum Select {
    Octospi(usize),
    Sdmmc(usize),
}

impl Select {
    fn of(self, links: &mut Links) -> &mut Link {
        match self {
            Select::Octospi(index) => &mut links.octospis[index],
            Select::Sdmmc(index) => &mut links.sdmmcs[index],
        }
    }
}

/// The registers of a delay block.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    link: Select,
    /// tinit and t∆ of this chip.
    initial: Time,
    step: Time,
    cr: u32,
    /// UNIT and SEL.
    cfgr: u32,
    /// When UNIT last changed, or SEN was set.
    since: Time,
}

/// Add a delay block.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let index = instance_index(name);
    let link =
        if name.starts_with("DLYBOS") { Select::Octospi(index) } else { Select::Sdmmc(index) };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        link,
        initial: cx.time("tinit(DLYB)"),
        step: cx.time("tDELTA(DLYB)"),
        cr: 0,
        cfgr: 0,
        since: Time::ZERO,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// A block does nothing by itself.
async fn behaviour(_: Cx<Regs>) {
    pending::<()>().await;
}

/// What LNG has for `input`, behind units of `unit` each.
fn length(input: Input, unit: Time) -> u32 {
    let (period, high) = (input.period.as_ps(), input.high.as_ps());
    (0..UNITS).fold(0, |length, index| {
        let delay = unit.as_ps() * u64::from(index + 1);
        // Where in its period the delayed clock is at a rising edge. One that
        // changes just then has not got through.
        let phase = (period - delay % period) % period;
        length | u32::from(phase > 0 && phase <= high) << index
    })
}

/// When LNG is valid after a change at `since` to units of `unit`.
fn valid_from(input: Input, unit: Time, since: Time) -> Time {
    let through = since.max(input.edge) + unit * u64::from(UNITS);
    let edges = (through - input.edge).as_ps().div_ceil(input.period.as_ps());
    input.edge + input.period * edges
}

impl Regs {
    fn unit(&self) -> Time {
        self.initial + self.step * u64::from((self.cfgr & UNIT) >> 8)
    }

    /// LNGF and LNG at `now`, with `input`: section 32.5.2.
    fn sampled(&self, input: Option<Input>, now: Time) -> u32 {
        let Some(input) = input.filter(|_| self.cr & SEN != 0) else { return 0 };
        let unit = self.unit();
        if now < valid_from(input, unit, self.since) {
            return 0;
        }
        LNGF | length(input, unit) << LNG.trailing_zeros()
    }

    /// Tell the peripheral of the output: table 299.
    fn tell(&self, cx: &mut BusCx) {
        let is_on = self.cr & DEN != 0;
        let delay = if is_on { self.unit() * u64::from(self.cfgr & SEL) } else { Time::ZERO };
        let link = self.link.of(&mut cx.shared_mut::<Shared>().u5.delay_blocks);
        (link.is_stopped, link.delay) = (self.cr & SEN != 0, delay);
    }

    fn check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.gate.is_on(cx) {
            return Ok(());
        }
        refused("a delay block with its peripheral's clock disabled in RCC")
    }

    /// The register at `offset`, a multiple of 4.
    fn get(&self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match offset {
            reg::CR => Ok(self.cr),
            reg::CFGR => {
                let now = cx.time();
                let input = self.link.of(&mut cx.shared_mut::<Shared>().u5.delay_blocks).input;
                Ok(self.cfgr | self.sampled(input, now))
            }
            _ => Err(self.names.no_model(offset)),
        }
    }
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The bits of a register that an access of `size` at `addr` has, and how far
/// up they are.
fn lanes(addr: u32, size: Size) -> (u32, u32) {
    let mask = match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    };
    (mask, 8 * (addr & 3))
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(cx)?;
        let (mask, shift) = lanes(addr, size);
        Ok(self.get((addr - self.base) & !3, cx)? >> shift & mask)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(cx)?;
        let offset = (addr - self.base) & !3;
        let (mask, shift) = lanes(addr, size);
        let value = self.get(offset, cx)? & !(mask << shift) | (value & mask) << shift;
        if offset == reg::CR {
            if value & !(SEN | DEN) != 0 {
                return refused("setting a reserved bit of DLYB_CR");
            }
            if value & !self.cr & SEN != 0 {
                self.since = cx.time();
            }
            self.cr = value;
        } else {
            if value & !(LNGF | LNG | UNIT | SEL) != 0 {
                return refused("setting a reserved bit of DLYB_CFGR");
            }
            if self.cr & SEN == 0 {
                return Ok(());
            }
            if value & SEL > UNITS {
                return Err(PeripheralFault::Undefined {
                    what: "a phase above 12 (DLYB_CFGR SEL), which a delay block does not have",
                });
            }
            if (value ^ self.cfgr) & UNIT != 0 {
                self.since = cx.time();
            }
            self.cfgr = value & (UNIT | SEL);
        }
        self.tell(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        self.tell(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A clock of 100 MHz, with an edge at 1 µs.
    const INPUT: Input =
        Input { edge: Time::from_us(1), period: Time::from_ns(10), high: Time::from_ns(5) };

    /// RM0456 rev 7 section 32.5.2: LNG has "the 12 unit delay values sampled
    /// at the rising edge of the input clock". Behind units of 1 ns the clock
    /// is high from 5 ns on, when it is about to fall, and low again at 10 ns,
    /// when it is about to rise.
    #[test]
    fn a_unit_that_changes_at_the_edge_has_its_level_before() {
        assert_eq!(length(INPUT, Time::from_ns(1)), 0b0001_1111_0000);
    }

    /// The model's reading of "after UNIT[6:0] bits changed" in section 32.5.2:
    /// the change goes through all twelve units, and the next rising edge
    /// samples them.
    #[test]
    fn the_length_is_valid_at_the_edge_after_twelve_units() {
        let valid = |unit, since| {
            valid_from(INPUT, Time::from_ns(unit), Time::from_ns(since)).as_ps() / 1000
        };
        assert_eq!(valid(1, 1_000), 1_020);
        assert_eq!(valid(1, 1_008), 1_020);
        assert_eq!(valid(1, 1_009), 1_030);
        assert_eq!(valid(3, 1_000), 1_040);
        assert_eq!(valid(1, 500), 1_020, "the clock began later");
    }
}
