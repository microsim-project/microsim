//! The power control, PWR: reference manual V1.9 chapter 2.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function has the two outputs follow the supply and the
//! LSI. EXTI has a line and a vector for each: see [`crate::exti`].
//!
//! # Voltage detector
//!
//! With PVDE set, PVD0 is 1 while VDD is below the threshold that PLS selects,
//! one as VDD rises and another as it falls (section 2.4.1 and datasheet V1.8
//! table 3-4). It is EXTI line 8 (section 2.2.2).
// TODO: measure on hardware how long the detector takes to start and to notice a
// change. No document says, and the model takes no time.
//!
//! # Automatic wake-up
//!
//! With AWUEN set, a counter counts the LSI, divided as AWUPSC has it. It wakes
//! the chip through EXTI line 9 after AWUWR + 1 counts (section 2.4.4), and
//! starts again. The output is high for half a period of the LSI then, so that
//! either edge serves: ch32fun's standby_autowake takes the falling one.
// TODO: measure on hardware the shape of the output, and when the counter
// starts.
//!
//! # Standby mode
//!
//! Deep sleep with PDDS set is Standby mode, which stops HCLK, and with it the
//! core, SysTick and the peripherals of [`stops`], which hold where they were.
//! The SRAM, the registers and the pins stay as they are (section 2.3.3). The
//! LSI runs on, and so do the IWDG and the automatic wake-up on it. RCC makes
//! the HSI the system clock: see [`crate::rcc`].
//!
//! An event or an interrupt from EXTI wakes the chip, that of PWR's two outputs
//! included. The core runs tWUSTDBY later, a parameter of the chip. The
//! datasheet's 200 us are "LDO stabilization time + HSI RC clock wake up + code
//! load time (take 128K as example)" (V1.8 table 3-13). The CH32V003 has 16 KB
//! of flash, so that it may be faster.
// TODO: measure on hardware the time to wake, and whether it depends on HPRE.
//!
//! With the option STANDYRST at 0 the chip is reset instead of going into
//! Standby mode, which sets RCC_RSTSCKR's LPWRRSTF. That is table 16-4's
//! reading. Section 3.2.2 has it the other way round, but then the chip as
//! shipped would reset, and ch32fun's examples go into Standby mode on it.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - the detector switched on with VDD between its two thresholds, or without a
//!   known voltage
//! - AWUEN without the LSI, which section 2.3.4 has as its clock, and a change
//!   of AWUPSC or AWUWR while it is set
//! - a wake-up every cycle of HCLK or more often
//! - deep sleep with PDDS clear: section 2.4.1 has it be Sleep mode, but the
//!   QingKe V2 manual V1.3 section 5.1 lets SysTick stop in deep sleep only
//! - what the peripherals refuse as the chip goes into Standby mode, such as a
//!   conversion of the ADC
//! - reserved bits, accesses other than words, and those with the clock off in
//!   RCC_APB1PCENR

use std::iter::once;

use microsim_core::PeripheralFault;
use microsim_core::chip::DomainId;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_stm32::gate::Gate;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::rcc::word_check;

/// The outputs, which EXTI has lines on.
pub const PVD_OUT: &str = "PWR_PVD0";
pub const AWU_OUT: &str = "PWR_AWU";

pub mod reg {
    pub const CTLR: u32 = 0x00;
    pub const CSR: u32 = 0x04;
    pub const AWUCSR: u32 = 0x08;
    pub const AWUWR: u32 = 0x0C;
    pub const AWUPSC: u32 = 0x10;
}

// PWR_CTLR, section 2.4.1.
pub const PDDS: u32 = 1 << 1;
pub const PVDE: u32 = 1 << 4;
const PLS: u32 = 0b111 << 5;
/// PWR_CSR, section 2.4.2.
pub const PVD0: u32 = 1 << 2;
/// PWR_AWUCSR, section 2.4.3.
pub const AWUEN: u32 = 1 << 1;

/// The registers of table 2-2.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTLR", offset: reg::CTLR, reset: Some(0) },
    ModelledRegister { name: "CSR", offset: reg::CSR, reset: Some(0) },
    ModelledRegister { name: "AWUCSR", offset: reg::AWUCSR, reset: Some(0) },
    ModelledRegister { name: "AWUWR", offset: reg::AWUWR, reset: Some(0x3F) },
    ModelledRegister { name: "AWUPSC", offset: reg::AWUPSC, reset: Some(0) },
];

/// What AWUPSC divides the LSI by, section 2.4.5.
const PRESCALERS: [u64; 16] =
    [1, 1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 10_240, 61_440];

/// Whether a peripheral of `kind` runs on HCLK alone, so that Standby mode
/// freezes it.
///
/// The others stay on the chip's clock, which goes on in Standby mode as a
/// measure of time. The IWDG and PWR count the LSI, EXTI and the ports see the
/// pins, and RCC and PWR stop and start the clocks. The ADC refuses Standby
/// mode while it works, and AFIO, FLASH and the debug module do nothing by
/// themselves.
pub fn stops(kind: &str) -> bool {
    matches!(kind, "tim1" | "tim2" | "usart" | "spi" | "i2c" | "dma" | "wwdg")
}

/// Add PWR.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let level = |pls: usize| {
        let volts = |edge: &str| {
            let symbol = format!("VPVD{pls}({edge})");
            *cx.voltages.get(&symbol).unwrap_or_else(|| panic!("the chip has no {symbol}"))
        };
        Thresholds { rising: volts("rising"), falling: volts("falling") }
    };
    let levels = std::array::from_fn(level);
    let rails = cx.sim.rails(cx.sim.component());
    let outputs = [PVD_OUT, AWU_OUT].map(|name| cx.signal(name));
    // Without rails the detector cannot be switched on.
    let gnd = rails.map_or(outputs[0], |rails| rails.gnd);
    let crossing = cx.sim.nets_mut().crossing_add_movable(gnd, gnd, 1.0, Time::ZERO);
    let [pvd, awu] = outputs.map(|net| Output {
        driver: cx.sim.driver_add(net, Electrical::PLACEHOLDER),
        driven: None,
    });
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        rails,
        levels,
        crossing,
        aimed: None,
        ctlr: 0,
        window: 0x3F,
        prescaler: 0,
        above: None,
        wakes: false,
        timer: None,
        wake_up: cx.time("tWUSTDBY"),
        starts: None,
        pvd,
        awu,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Have the outputs follow what they show, and wait for the next change.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let followed = cx.access(|regs, bus| {
            let starts = regs.clocks_start(bus);
            let supply = regs.pvd_follow(bus)?;
            Ok((starts, supply, regs.awu_follow(bus)?))
        });
        let (starts, supply, wake) = match followed {
            Ok(followed) => followed,
            Err(fault) => return cx.fault(fault),
        };
        let waits = once(cx.written()).chain(supply.map(|net| cx.changed(net)));
        let wake = wake.map(|cycle| [cx.until(cycle), cx.clock_changed()]);
        let waits = waits.chain(starts.map(|cycle| cx.until(cycle)));
        first(waits.chain(wake.into_iter().flatten())).await;
    }
}

/// What the detector compares VDD with as it rises, and as it falls.
#[derive(Clone, Copy)]
struct Thresholds {
    rising: Voltage,
    falling: Voltage,
}

/// A signal to EXTI.
#[derive(Clone, Copy)]
struct Output {
    driver: DriverId,
    /// What it was last driven to.
    driven: Option<bool>,
}

impl Output {
    fn drive(&mut self, high: bool, cx: &mut BusCx) {
        if self.driven.replace(high) != Some(high) {
            cx.drive(self.driver, if high { Drive::High } else { Drive::Low });
        }
    }
}

/// The counter of the automatic wake-up while it runs.
#[derive(Clone, Copy)]
struct Timer {
    /// When the LSI that it counts started.
    lsi: Time,
    /// The LSI's edge of the next wake-up.
    next: u64,
    /// The cycle at which the output falls, while it is high.
    falls: Option<u64>,
}

/// The registers of PWR.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    rails: Option<Rails>,
    /// By PLS.
    levels: [Thresholds; 8],
    crossing: InputId,
    /// What the crossing compares VDD with.
    aimed: Option<Voltage>,
    ctlr: u32,
    /// AWUWR.
    window: u32,
    /// AWUPSC.
    prescaler: u32,
    /// Whether VDD is above the threshold, while the detector is on.
    above: Option<bool>,
    /// AWUEN.
    wakes: bool,
    timer: Option<Timer>,
    /// tWUSTDBY.
    wake_up: Time,
    /// The cycle at which HCLK starts again, while the chip wakes from Standby
    /// mode.
    starts: Option<u64>,
    pvd: Output,
    awu: Output,
}

/// PWR refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// PWR refusing something whose outcome the documents leave open.
fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

impl Regs {
    /// Go into Standby mode.
    fn standby_enter(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.ctlr & PDDS == 0 {
            return undefined("deep sleep (PFIC_SCTLR SLEEPDEEP) with PWR_CTLR's PDDS clear");
        }
        if cx.shared::<Shared>().loaded.standby_resets {
            cx.hold_in_reset(Reset::LowPower);
            return Ok(());
        }
        cx.gate(Regs::stopped(cx), false);
        Ok(())
    }

    /// Wake from Standby mode, on the HSI, which RCC selected on the way in.
    fn standby_leave(&mut self, cx: &mut BusCx) {
        let hz = u128::from(cx.shared::<Shared>().clocks.rate().hz);
        let ps = u128::from(self.wake_up.as_ps());
        let cycles = ((ps * hz).div_ceil(1_000_000_000_000) as u64).max(1);
        cx.core_halt(cycles);
        // A domain runs from the edge after the one that opens it.
        self.starts = Some(cx.cycle + cycles - 1);
    }

    /// Start HCLK again once the chip has woken. The cycle of that, if it is
    /// still to come.
    fn clocks_start(&mut self, cx: &mut BusCx) -> Option<u64> {
        let cycle = self.starts?;
        if cx.cycle < cycle {
            return Some(cycle);
        }
        self.starts = None;
        cx.gate(Regs::stopped(cx), true);
        None
    }

    /// The domain of what Standby mode stops.
    fn stopped(cx: &BusCx) -> DomainId {
        cx.shared::<Shared>().stopped.expect("the family says what stops")
    }

    /// Compare VDD with the threshold, and drive the detector's output. Returns
    /// the net to watch.
    fn pvd_follow(&mut self, cx: &mut BusCx) -> Result<Option<NetId>, PeripheralFault> {
        if self.ctlr & PVDE == 0 {
            self.above = None;
            self.pvd.drive(false, cx);
            return Ok(None);
        }
        let Some(Rails { vcc, gnd, .. }) = self.rails else {
            return refused("the PVD with no voltage known for VDD");
        };
        let is_above = |volts| match cx.nets.crossing(vcc, gnd, volts) {
            Level::High => Ok(true),
            Level::Low => Ok(false),
            _ => refused("the PVD with no voltage known for VDD"),
        };
        let Thresholds { rising, falling } = self.levels[((self.ctlr & PLS) >> 5) as usize];
        let above = match self.above {
            Some(true) => is_above(falling)?,
            None if is_above(falling)? && !is_above(rising)? => {
                return undefined("the PVD switched on with VDD between its two thresholds");
            }
            Some(false) | None => is_above(rising)?,
        };
        self.above = Some(above);
        let volts = if above { falling } else { rising };
        if self.aimed.replace(volts) != Some(volts) {
            cx.crossing_aim(self.crossing, vcc, gnd, volts);
        }
        self.pvd.drive(!above, cx);
        Ok(Some(vcc))
    }

    /// The LSI's edges from one wake-up to the next.
    fn period(&self) -> u64 {
        PRESCALERS[self.prescaler as usize] * u64::from(self.window + 1)
    }

    /// Count the LSI, and drive the wake-up's output. Returns the cycle of its
    /// next change.
    fn awu_follow(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        if !self.wakes {
            self.timer = None;
            self.awu.drive(false, cx);
            return Ok(None);
        }
        let period = self.period();
        let now = cx.clock.time_of_edge(cx.cycle);
        let lsi = &cx.shared::<Shared>().lsi;
        let half = Time::from_ps(500_000_000_000 / lsi.hz());
        let Some((lsi_since, first)) = lsi.started().zip(lsi.edge_at_or_after(now)) else {
            return undefined("the automatic wake-up (PWR_AWUCSR AWUEN) without the LSI");
        };
        let start = Timer { lsi: lsi_since, next: first + period, falls: None };
        let mut timer = self.timer.unwrap_or(start);
        if timer.lsi != lsi_since {
            return undefined("the automatic wake-up (PWR_AWUCSR AWUEN) after the LSI stopped");
        }
        let time = |edge| lsi.edge(edge).expect("the LSI runs");
        let cycle_of = |time| cx.clock.edge_at_or_after(time);
        if timer.falls.is_some_and(|cycle| cx.cycle >= cycle) {
            timer.falls = None;
        }
        let rises = cycle_of(time(timer.next));
        if cx.cycle >= rises {
            let falls = cycle_of(time(timer.next) + half).max(cx.cycle + 1);
            timer.next += period;
            if timer.falls.is_some() || cycle_of(time(timer.next)) <= falls {
                return undefined("an automatic wake-up in every cycle of HCLK or more often");
            }
            timer.falls = Some(falls);
        }
        let next = timer.falls.unwrap_or_else(|| cycle_of(time(timer.next)));
        self.timer = Some(timer);
        self.awu.drive(timer.falls.is_some(), cx);
        Ok(Some(next))
    }

    /// The offset of the register at `addr`, if PWR takes an access there.
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = (addr - self.base) & !3;
        if !REGISTERS.iter().any(|register| register.offset == offset) {
            return Err(self.names.no_model(offset));
        }
        if !self.gate.is_on(cx) {
            return refused("PWR with its clock disabled in RCC_APB1PCENR");
        }
        word_check(size)?;
        Ok(offset)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match self.check(addr, size, cx)? {
            reg::CTLR => self.ctlr,
            reg::CSR if self.above == Some(false) => PVD0,
            reg::AWUCSR if self.wakes => AWUEN,
            reg::CSR | reg::AWUCSR => 0,
            reg::AWUWR => self.window,
            _ => self.prescaler,
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        let bits = match offset {
            reg::CTLR => PLS | PVDE | PDDS,
            reg::CSR => PVD0,
            reg::AWUCSR => AWUEN,
            reg::AWUWR => 0x3F,
            _ => 0xF,
        };
        if value & !bits != 0 {
            return refused("setting a reserved bit of PWR");
        }
        let old = match offset {
            reg::AWUWR => self.window,
            _ => self.prescaler,
        };
        match offset {
            reg::CTLR => {
                if (self.ctlr ^ value) & PLS != 0 {
                    // Another threshold compares anew.
                    self.above = None;
                }
                self.ctlr = value;
            }
            // Read-only.
            reg::CSR => {}
            reg::AWUCSR => self.wakes = value != 0,
            _ if self.wakes && value != old => {
                return undefined("a change of PWR_AWUWR or PWR_AWUPSC while AWUEN is set");
            }
            reg::AWUWR => self.window = value,
            _ => self.prescaler = value,
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        match mode {
            Some(_) => self.standby_enter(cx)?,
            None => self.standby_leave(cx),
        }
        Ok(true)
    }

    /// RCC_APB1PRSTR's PWRRST.
    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod standby_tests;
#[cfg(test)]
mod tests;
