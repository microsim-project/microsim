//! The clock controller. DS40002204A chapter 10.
//!
//! The main clock comes from the 16/20 MHz oscillator, OSC20M, after a reset,
//! or from the 32.768 kHz oscillator, OSCULP32K. The prescaler divides it for
//! the CPU and the peripherals, which share one clock, CLK_PER. The frequencies
//! of the oscillators and how long they take to start are parameters of the
//! chip's description.
//!
//! A write of MCLKCTRLB changes the prescaler one cycle later. A write of
//! CLKSEL starts the other oscillator, and the clock changes once that is
//! ready: "The start-up time of this oscillator is the analog start-up time
//! plus four oscillator cycles" (sections 10.3.4.1.1 and 10.3.4.1.2). SOSC is
//! set until then. An oscillator that RUNSTDBY keeps on takes the four cycles
//! alone (sections 10.5.5 and 10.5.8).
//!
//! OSC20MS and OSC32KS are set while the oscillator is the main clock's, as a
//! status bit stays clear while RUNSTDBY alone keeps it on (section 10.5.4).
//!
//! Not modelled, so that they fault: a clock from the EXTCLK or TOSC pins, the
//! clock output on a pin, and the calibration of OSC20M, which differs from
//! chip to chip.
//!
//! Not settled: how many cycles of either clock a switch takes beside the start
//! of the oscillator, what a second write of CLKSEL does during one, and
//! whether an oscillator that RUNSTDBY keeps on runs in power-down mode. The
//! bit "forces the oscillator ON in all modes" (section 10.5.5), but "All other
//! clock sources will be OFF" (section 11.3.2.2). The last two fault.
// TODO: measure on an ATtiny1614 how long a switch of the main clock takes.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::{Rate, Time, first};

use super::description::ModelledRegister;
use super::pins::Shared;
use super::slpctrl::Mode;

const MCLKCTRLA: u32 = 0x00;
const MCLKCTRLB: u32 = 0x01;
const MCLKLOCK: u32 = 0x02;
const MCLKSTATUS: u32 = 0x03;
const OSC20MCTRLA: u32 = 0x10;
const OSC20MCALIBA: u32 = 0x11;
const OSC20MCALIBB: u32 = 0x12;
const OSC32KCTRLA: u32 = 0x18;
const XOSC32KCTRLA: u32 = 0x1C;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "MCLKCTRLA", offset: MCLKCTRLA, reset: Some(0) },
    ModelledRegister { name: "MCLKCTRLB", offset: MCLKCTRLB, reset: Some(DIVIDED_BY_6) },
    ModelledRegister { name: "MCLKLOCK", offset: MCLKLOCK, reset: None },
    ModelledRegister { name: "MCLKSTATUS", offset: MCLKSTATUS, reset: None },
    ModelledRegister { name: "OSC20MCTRLA", offset: OSC20MCTRLA, reset: Some(0) },
    ModelledRegister { name: "OSC20MCALIBA", offset: OSC20MCALIBA, reset: None },
    ModelledRegister { name: "OSC20MCALIBB", offset: OSC20MCALIBB, reset: None },
    ModelledRegister { name: "OSC32KCTRLA", offset: OSC32KCTRLA, reset: Some(0) },
    ModelledRegister { name: "XOSC32KCTRLA", offset: XOSC32KCTRLA, reset: Some(0) },
];

/// The registers that CCP protects, by their offsets. Table 10-2.
pub const PROTECTED: [u32; 8] = [
    MCLKCTRLA,
    MCLKCTRLB,
    MCLKLOCK,
    OSC20MCTRLA,
    OSC20MCALIBA,
    OSC20MCALIBB,
    OSC32KCTRLA,
    XOSC32KCTRLA,
];

/// The bits of MCLKCTRLA. Section 10.5.1.
const CLKOUT: u8 = 1 << 7;
const CLKSEL: u8 = 0b11;
/// The bits of MCLKCTRLB. Section 10.5.2.
const PDIV_SHIFT: u8 = 1;
const PDIV: u8 = 0b1111 << PDIV_SHIFT;
const PEN: u8 = 1 << 0;
/// MCLKCTRLB after a reset: the prescaler divides by 6.
const DIVIDED_BY_6: u8 = 0x8 << PDIV_SHIFT | PEN;
const LOCKEN: u8 = 1 << 0;
/// The bits of MCLKSTATUS. Section 10.5.4.
const OSC32KS: u8 = 1 << 5;
const OSC20MS: u8 = 1 << 4;
const SOSC: u8 = 1 << 0;
/// The bit of OSC20MCTRLA and OSC32KCTRLA. Sections 10.5.5 and 10.5.8.
const RUNSTDBY: u8 = 1 << 1;

/// The oscillator cycles that it takes to open an oscillator's clock gate.
/// Section 10.5.5.
const GATE_CYCLES: u64 = 4;

/// What the prescaler divides by after a reset. Section 10.3.3.
const RESET_DIVISION: u64 = 6;

/// An oscillator of the chip.
#[derive(Clone, Copy, Debug)]
pub struct Oscillator {
    pub rate: Rate,
    /// The analog start-up time.
    pub start_up: Time,
}

impl Oscillator {
    /// How long it takes to open its clock gate.
    fn gate(self) -> Time {
        Time::from_ps(GATE_CYCLES * 1_000_000_000_000 / self.rate.hz)
    }

    /// What comes of it with the prescaler dividing by `division`.
    fn divided(self, division: u64) -> Rate {
        self.rate.derived(self.rate.nominal_hz / division)
    }
}

/// A source of the main clock, as CLKSEL numbers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Osc20m = 0,
    Osculp32k = 1,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// OSC20M and OSCULP32K.
    oscillators: [Oscillator; 2],
    /// Whether the chip has XOSC32K, which the 0-series has not.
    has_crystal: bool,
    /// When each of them has started that RUNSTDBY keeps on.
    kept: [Option<Time>; 2],
    source: Source,
    /// The source that the main clock switches to, and when that is ready.
    switching: Option<(Source, Time)>,
    ctrlb: u8,
    locked: bool,
}

pub type Clkctrl = Async<Regs>;

/// The clock controller at `base`, as after a reset, with the oscillators
/// OSC20M and OSCULP32K, and the one for a crystal if `has_crystal`.
pub fn new(base: u16, osc20m: Oscillator, osculp32k: Oscillator, has_crystal: bool) -> Clkctrl {
    let regs = Regs {
        base: base.into(),
        oscillators: [osc20m, osculp32k],
        has_crystal,
        kept: [None; 2],
        source: Source::Osc20m,
        switching: None,
        ctrlb: DIVIDED_BY_6,
        locked: false,
    };
    Async::new(regs, behaviour)
}

/// CLK_PER after a reset, from OSC20M of the rate `osc20m`. Table 10-1.
pub fn reset_rate(osc20m: Rate) -> Rate {
    osc20m.derived(osc20m.nominal_hz / RESET_DIVISION)
}

/// Switch the main clock once the oscillator it goes to is ready.
async fn behaviour(cx: Cx<Regs>) {
    // The chip starts from OSC20M again after a reset.
    cx.access(|regs, bus| {
        let rate = regs.rate();
        if bus.clock.rate() != rate {
            bus.frequency_set(bus.cycle + 1, rate);
        }
        regs.tell(bus);
    });
    loop {
        let Some((source, ready)) = cx.regs(|regs| regs.switching) else {
            cx.written().await;
            continue;
        };
        // The prescaler may change meanwhile, and with it the edges' times.
        let edge = cx.nets(|_, clock| clock.edge_at_or_after(ready));
        if first([cx.until(edge), cx.clock_changed()]).await.0 != 0 {
            continue;
        }
        cx.access(|regs, bus| {
            regs.source = source;
            regs.switching = None;
            bus.clock_switch(bus.cycle + 1, regs.rate(), ready);
            regs.tell(bus);
        });
    }
}

impl Regs {
    /// CLK_PER.
    fn rate(&self) -> Rate {
        let division = if self.ctrlb & PEN != 0 { self.division().unwrap_or(1) } else { 1 };
        self.oscillators[self.source as usize].divided(division)
    }

    /// Have TCD0 know when OSC20M has started, if it runs without it.
    fn tell(&self, cx: &mut BusCx) {
        let is_main = self.source == Source::Osc20m;
        let ready = if is_main { Some(Time::ZERO) } else { self.kept[0] };
        if cx.shared::<Shared>().osc20m != ready {
            cx.shared_mut::<Shared>().osc20m = ready;
        }
    }

    /// When `source` has started, if it runs for another than the main clock.
    fn started(&self, source: Source, cx: &BusCx) -> Option<Time> {
        let user = cx.shared::<Shared>().osc20m_user.filter(|_| source == Source::Osc20m);
        self.kept[source as usize].into_iter().chain(user).min()
    }

    /// What PDIV divides by, unless it is reserved. Section 10.5.2.
    fn division(&self) -> Option<u64> {
        const DIVISIONS: [u64; 13] = [2, 4, 8, 16, 32, 64, 0, 0, 6, 10, 12, 24, 48];
        let division = DIVISIONS.get(usize::from((self.ctrlb & PDIV) >> PDIV_SHIFT));
        division.copied().filter(|&division| division != 0)
    }

    /// How long the main clock takes to start as the chip wakes from `mode`,
    /// in which it stops.
    pub fn start_up(&self, mode: Mode) -> Time {
        let oscillator = self.oscillators[self.source as usize];
        match mode {
            Mode::Idle => Time::ZERO,
            _ if self.kept[self.source as usize].is_some() => oscillator.gate(),
            _ => oscillator.start_up + oscillator.gate(),
        }
    }

    /// Have the main clock switch to what CLKSEL of `value` says.
    fn select(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
        if value & CLKOUT != 0 {
            return unmodelled("the clock output on a pin (CLKCTRL.MCLKCTRLA.CLKOUT)");
        }
        let source = match value & CLKSEL {
            0 => Source::Osc20m,
            1 => Source::Osculp32k,
            2 if !self.has_crystal => {
                return Err(PeripheralFault::Undefined {
                    what: "a reserved source of the main clock (CLKCTRL.MCLKCTRLA.CLKSEL)",
                });
            }
            _ => return unmodelled("a main clock from EXTCLK or XOSC32K (CLKCTRL.MCLKCTRLA)"),
        };
        match self.switching {
            Some((target, _)) if target == source => {}
            Some(_) => {
                return unmodelled(
                    "a write of CLKCTRL.MCLKCTRLA.CLKSEL while the main clock switches (SOSC)",
                );
            }
            None if source == self.source => {}
            None => {
                let Oscillator { start_up, .. } = self.oscillators[source as usize];
                let on = self.started(source, cx).unwrap_or(now + start_up);
                let ready = on.max(now) + self.oscillators[source as usize].gate();
                self.switching = Some((source, ready));
            }
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let kept = |source: Source| if self.kept[source as usize].is_some() { RUNSTDBY } else { 0 };
        let value = match addr - self.base {
            MCLKCTRLA => self.switching.map_or(self.source, |(target, _)| target) as u8,
            MCLKCTRLB => self.ctrlb,
            MCLKLOCK => self.locked.into(),
            MCLKSTATUS => {
                let user = cx.shared::<Shared>().osc20m_user;
                let is_stable = user.is_some_and(|ready| ready <= cx.time());
                let running = match self.source {
                    Source::Osc20m => OSC20MS,
                    Source::Osculp32k if is_stable => OSC32KS | OSC20MS,
                    Source::Osculp32k => OSC32KS,
                };
                running | if self.switching.is_some() { SOSC } else { 0 }
            }
            OSC20MCTRLA => kept(Source::Osc20m),
            OSC32KCTRLA => kept(Source::Osculp32k),
            XOSC32KCTRLA => 0,
            OSC20MCALIBA | OSC20MCALIBB => return Err(CALIBRATION),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    /// The chip lets a write of a protected register through only while CCP
    /// allows it.
    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        let now = cx.time();
        let mut keep = |source: Source| {
            let kept = &mut self.kept[source as usize];
            // The main clock's has started already.
            let start_up = self.oscillators[source as usize].start_up;
            let ready = if source == self.source { Time::ZERO } else { now + start_up };
            *kept = (value & RUNSTDBY != 0).then(|| kept.unwrap_or(ready));
        };
        match addr - self.base {
            MCLKCTRLA | MCLKCTRLB | MCLKLOCK if self.locked => {}
            MCLKCTRLA => self.select(value, cx)?,
            MCLKCTRLB => {
                let before = std::mem::replace(&mut self.ctrlb, value & (PDIV | PEN));
                if value & PEN != 0 && self.division().is_none() {
                    self.ctrlb = before;
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved prescaler setting (CLKCTRL.MCLKCTRLB.PDIV)",
                    });
                }
                if cx.clock.rate() != self.rate() {
                    cx.frequency_set(cx.cycle + 1, self.rate());
                }
            }
            MCLKLOCK => self.locked = value & LOCKEN != 0,
            // Read-only.
            MCLKSTATUS => {}
            OSC20MCTRLA => {
                keep(Source::Osc20m);
                self.tell(cx);
            }
            OSC32KCTRLA => keep(Source::Osculp32k),
            XOSC32KCTRLA if value == 0 => {}
            XOSC32KCTRLA => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the 32.768 kHz crystal oscillator (CLKCTRL.XOSC32KCTRLA)",
                });
            }
            OSC20MCALIBA | OSC20MCALIBB => return Err(CALIBRATION),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

/// What an access to OSC20M's calibration faults with.
const CALIBRATION: PeripheralFault = PeripheralFault::Unmodelled {
    what: "the calibration of the 16/20 MHz oscillator, which differs from chip to chip",
};

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.switching.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "standby or power-down mode while the main clock switches",
            });
        }
        if mode == Some(Mode::PowerDown.code()) && self.kept.iter().any(Option::is_some) {
            return Err(PeripheralFault::Unmodelled {
                what: "power-down mode with an oscillator told to run in standby (RUNSTDBY)",
            });
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
