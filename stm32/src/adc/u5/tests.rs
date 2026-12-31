//! The bench of the tests of ADC1 and ADC4.

use std::collections::BTreeMap;

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Level, SourceId};
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use crate::rcc::u5::tests::pass;
use crate::stm32u545::{Standalone, device, part};
use crate::{Config, Param};

pub const PWR_SVMCR: u32 = 0x4602_0810;
pub const ASV: u32 = 1 << 30;
pub const SYSCFG_CFGR1: u32 = 0x4600_0404;
/// ANASWVDD and BOOSTEN in SYSCFG_CFGR1.
pub const ON_VDD: u32 = 1 << 9;
pub const BOOSTER: u32 = 1 << 8;
pub const RCC_CR: u32 = 0x4602_0C00;
pub const AHB1ENR: u32 = 0x4602_0C88;
pub const AHB2ENR1: u32 = 0x4602_0C8C;
pub const AHB3ENR: u32 = 0x4602_0C94;
pub const APB1ENR1: u32 = 0x4602_0C9C;
pub const APB2ENR: u32 = 0x4602_0CA4;
pub const APB3ENR: u32 = 0x4602_0CA8;
pub const CCIPR3: u32 = 0x4602_0CE8;
pub const TIM6: u32 = 0x4000_1000;
pub const VDDA: f64 = 3.3;

/// An STM32U545 and the registers of the ADC at `BASE`.
pub struct Bench<const BASE: u32> {
    pub mcu: Standalone,
    sources: BTreeMap<String, SourceId>,
}

/// A typical chip.
pub fn config() -> Config {
    Config::new(device()).params(Param::Typical).skip_start_up()
}

/// A typical STM32U545VET, whose pin 21 is VREF+.
pub fn with_vref() -> Config {
    let part = Box::leak(Box::new(part("STM32U545VET").unwrap()));
    Config::new(part).params(Param::Typical).skip_start_up()
}

impl<const BASE: u32> Bench<BASE> {
    /// The chip on [`VDDA`], which is in use, and with its analog switches on
    /// VDD.
    #[track_caller]
    pub fn of(mut mcu: Standalone) -> Self {
        mcu.volts_set(VDDA);
        let mut b = Bench { mcu, sources: BTreeMap::new() };
        b.or(AHB3ENR, 1 << 2).or(APB3ENR, 1 << 1).us(1);
        b.put(PWR_SVMCR, ASV).put(SYSCFG_CFGR1, ON_VDD).us(1);
        b
    }

    #[track_caller]
    pub fn put(&mut self, address: u32, value: u32) -> &mut Self {
        self.mcu.write(address, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    pub fn or(&mut self, address: u32, bits: u32) -> &mut Self {
        let value = self.mcu.read(address, Size::Word).unwrap();
        self.put(address, value | bits)
    }

    /// Write a register of the ADC, and read one.
    #[track_caller]
    pub fn set(&mut self, register: u32, value: u32) -> &mut Self {
        self.put(BASE + register, value)
    }

    #[track_caller]
    pub fn get(&mut self, register: u32) -> u32 {
        self.mcu.read(BASE + register, Size::Word).unwrap()
    }

    #[track_caller]
    pub fn after(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    #[track_caller]
    pub fn us(&mut self, time: u64) -> &mut Self {
        self.after(Time::from_us(time))
    }

    /// Go on by cycles of HCLK.
    #[track_caller]
    pub fn cycles(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        self.mcu.advance_to(end).unwrap();
        self
    }

    /// Put `pin` at `volts` now.
    pub fn volts(&mut self, pin: &str, volts: f64) -> &mut Self {
        if let Some(&source) = self.sources.get(pin) {
            let now = self.mcu.sim.now();
            self.mcu.nets_mut().source_set(source, volts, now);
        } else {
            let (net, gnd) = (self.mcu.pad(pin).unwrap(), self.mcu.rails.gnd);
            let source = self.mcu.sim.source_add(net, gnd, volts);
            self.sources.insert(pin.into(), source);
        }
        self
    }

    /// Put VREF+, of [`with_vref`], at `volts` now.
    pub fn vref(&mut self, volts: f64) -> &mut Self {
        let (net, gnd) = (self.mcu.nets().find("VREF+").unwrap(), self.mcu.rails.gnd);
        if let Some(&source) = self.sources.get("VREF+") {
            self.mcu.sim.source_set(source, volts);
        } else {
            let source = self.mcu.sim.source_add(net, gnd, volts);
            self.sources.insert("VREF+".into(), source);
        }
        self
    }

    /// What a write of a register is refused with.
    #[track_caller]
    pub fn refused(&mut self, register: u32, value: u32) -> &'static str {
        what(self.mcu.write(BASE + register, Size::Word, value).unwrap_err())
    }

    /// What the run stops at within the next `time`.
    #[track_caller]
    pub fn fault(&mut self, time: Time) -> &'static str {
        let until = self.mcu.sim.now() + time;
        what(self.mcu.advance_to(until).unwrap_err())
    }

    /// Have an update of TIM6 every `period` cycles as its TRGO.
    pub fn tim6(&mut self, period: u32) -> &mut Self {
        // TIM6_CR2's MMS, and TIM6_ARR.
        self.or(APB1ENR1, 1 << 4).us(1).put(TIM6 + 4, 0b010 << 4).put(TIM6 + 0x2C, period - 1)
    }

    /// Start TIM6.
    pub fn run(&mut self) -> &mut Self {
        self.put(TIM6, 1)
    }

    /// The times at which `signal` went to `level`.
    pub fn went(&self, signal: &str, level: Level) -> Vec<Time> {
        let net = self.mcu.nets().find(signal).unwrap();
        let history = self.mcu.nets().history(net).iter();
        history.filter(|(_, now)| *now == level).map(|&(time, _)| time).collect()
    }

    pub fn rises(&self, signal: &str) -> Vec<Time> {
        self.went(signal, Level::High)
    }

    pub fn kinds(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    pub fn allow(&mut self, kind: FindingKind) -> &mut Self {
        self.mcu.sim.allow(kind);
        self
    }
}

pub fn what(fault: Fault) -> &'static str {
    match fault {
        Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. } => match fault {
            PeripheralFault::Undefined { what } | PeripheralFault::Unmodelled { what } => what,
            fault => panic!("{fault:?}"),
        },
        fault => panic!("{fault:?}"),
    }
}
