//! Reset and clock control: reference manual V1.9 chapter 3.
//!
//! The chip starts from the 24 MHz HSI with HCLK a third of it, 8 MHz.
//! RCC_CFGR0's SW switches SYSCLK to the HSE or the PLL, which doubles the HSI
//! or the HSE. "Switching between clock sources must occur only when the target
//! clock source is ready" (section 3.3.5.1), so asking for one that is not is a
//! fault, and SWS shows the new clock at once. HCLK is SYSCLK divided by HPRE,
//! and the peripherals run from it.
//!
//! The HSE takes a crystal of 4 to 25 MHz (datasheet V1.8 table 3-10) between
//! PA1 and PA2, which AFIO_PCFR1's PA1PA2_RM has to give it first: see
//! [`crate::afio`]. With HSEBYP set, it takes a clock on PA1 in its place, from
//! the same range (table 3-9), and SYSCLK has that clock's edges: see
//! [`microsim_stm32::bypass`]. A clock that is not there, or that changes while
//! HSEON is set, is a fault. "This bit needs to be written with HSEON at 0"
//! (section 3.4.1), and one write may set both.
// TODO: measure on hardware whether the bypass needs PA1PA2_RM set, and whether
// PA2 stays a GPIO pin with it.
//!
//! HSITRIM moves the HSI by 60 kHz a step from where 16 has it. The nominal
//! frequency, by which the flash's latency goes, stays 24 MHz.
// TODO: measure on hardware that a higher value is a higher frequency, as with
// the STM32's. The manual does not say.
//!
//! MCO puts SYSCLK, the HSI, the HSE or the PLL out on its signal, which PC4
//! carries as a multiplexed output (section 3.3.5.4): see
//! [`microsim_stm32::mco`]. With no clock selected it leaves PC4 to TIM1. A
//! clock that is off is a fault.
// TODO: measure on hardware what PC4 does with no clock selected or with a clock
// that is off, and with TIM1 on it too.
//!
//! No document gives the time the PLL takes to lock. The model has
//! [`PLL_LOCK`], so that firmware that does not wait for PLLRDY is found out.
//!
//! The clock security system, CSSON, watches the HSE and changes nothing here,
//! as the crystal of the model does not fail.
//!
//! ADCPRE divides HCLK for the ADC, which follows it on the signals
//! [`ADC_PRESCALER`].
//!
//! RCC_INTR has the interrupts for clocks that have become ready: see
//! [`ready`].
//!
//! Standby mode stops the HSI, the HSE and the PLL. The chip wakes on the HSI,
//! with HPRE as it was, and firmware starts the others anew (section 3.4.1).
// TODO: measure on hardware that HPRE stays, and whether HSIRDYF is set as the
// chip wakes with HSIRDYIE set. It is not here.
//!
//! SRAMEN clear stops the SRAM's clock in Sleep mode. Only the DMA would
//! notice, and so the two together are a fault.
//!
//! Not modelled, and a fault: Standby mode with a clock on MCO, an HCLK that is
//! not a whole number of hertz, turning off a clock that SYSCLK or the PLL runs
//! from, switching an oscillator on again before its ready flag drops, accesses
//! other than words, and reserved bits.
//!
//! HSICAL differs from chip to chip, and the model reads it as 0.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::sim::{Rate, Time};
use microsim_stm32::bypass::{self, Bypass};
use microsim_stm32::crystal::Accepts;
use microsim_stm32::gate::{self, Gate};
use microsim_stm32::hsi::Hsi;
use microsim_stm32::mco::{self, Output, Source};
use microsim_stm32::oscillator::{Oscillator, Requester};
use microsim_stm32::peripheral_reset::{PeripheralResets, ResetRegister};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, Taken,
};

use self::ready::{HSERDYF, HSIRDYF, LSIRDYF, PLLRDYF, Ready};
use crate::flash::sysclk_check;

mod ready;

const CTLR: u32 = 0x00;
const CFGR0: u32 = 0x04;
const INTR: u32 = 0x08;
const APB2PRSTR: u32 = 0x0C;
const APB1PRSTR: u32 = 0x10;
const AHBPCENR: u32 = 0x14;
const APB2PCENR: u32 = 0x18;
const APB1PCENR: u32 = 0x1C;
const RSTSCKR: u32 = 0x24;

// RCC_CTLR, section 3.4.1.
const HSION: u32 = 1 << 0;
const HSIRDY: u32 = 1 << 1;
const HSITRIM: u32 = 0b1_1111 << 3;
const HSICAL: u32 = 0xFF << 8;
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
const HSEBYP: u32 = 1 << 18;
const CSSON: u32 = 1 << 19;
const PLLON: u32 = 1 << 24;
const PLLRDY: u32 = 1 << 25;
const CTLR_BITS: u32 =
    HSION | HSIRDY | HSITRIM | HSICAL | HSEON | HSERDY | HSEBYP | CSSON | PLLON | PLLRDY;
/// HSITRIM at 16, "which can adjust the HSI to 24MHz ±1%".
const HSITRIM_RESET: u32 = 16 << 3;
/// "The change of HSICAL is adjusted about 60kHz per step", and HSITRIM is
/// superimposed on HSICAL.
const HSITRIM_STEP_HZ: i64 = 60_000;
/// RCC_CTLR after a reset, without its ready flags.
const CTLR_RESET: u32 = HSITRIM_RESET | HSION;

// RCC_CFGR0, section 3.4.2.
const SW: u32 = 0b11;
const SWS: u32 = 0b11 << 2;
const HPRE: u32 = 0b1111 << 4;
const ADCPRE: u32 = 0b1_1111 << 11;
const PLLSRC: u32 = 1 << 16;
const MCO: u32 = 0b111 << 24;
/// MCO's values that put no clock out have this bit clear.
const MCO_ON: u32 = 0b100 << 24;
/// SW's and SWS's values.
const HSI: u32 = 0b00;
const HSE: u32 = 0b01;
const PLL: u32 = 0b10;
const CFGR0_RESET: u32 = 0b0010 << 4;

/// The signals with the bits of RCC_CFGR0's ADCPRE, the low one first.
pub const ADC_PRESCALER: [&str; 5] =
    ["RCC_ADCPRE0", "RCC_ADCPRE1", "RCC_ADCPRE2", "RCC_ADCPRE3", "RCC_ADCPRE4"];

// RCC_INTR, section 3.4.3.
/// PLLRDYIE, HSERDYIE, HSIRDYIE and LSIRDYIE.
const READY_ENABLES: u32 = ready::FLAGS << 8;
/// The flags with CSSF, which are read-only.
const FLAGS: u32 = ready::FLAGS | 1 << 7;
/// CSSC, PLLRDYC, HSERDYC, HSIRDYC and LSIRDYC, and the reserved bit 17, which
/// WCH's start-up code sets with them.
const CLEARS: u32 = 0b1_1111 << 16 | 1 << 23;

/// Bit 3 of RCC_APB2PCENR, which other chips have for their port B. Section
/// 3.4.7 has it reserved and read-only, and ch32fun sets it in all its
/// programs.
// TODO: measure on hardware that it reads 0.
const IOPBEN: u32 = 1 << 3;

/// RCC_AHBPCENR's SRAMEN, section 3.4.6, which acts in Sleep mode only.
const SRAMEN: u32 = 1 << 2;

// RCC_RSTSCKR, section 3.4.9.
const LSION: u32 = 1 << 0;
const LSIRDY: u32 = 1 << 1;
const RMVF: u32 = 1 << 24;
const PINRSTF: u32 = 1 << 26;
const PORRSTF: u32 = 1 << 27;
const SFTRSTF: u32 = 1 << 28;
const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;
const LPWRRSTF: u32 = 1 << 31;
const RESET_FLAGS: u32 = PINRSTF | PORRSTF | SFTRSTF | IWDGRSTF | WWDGRSTF | LPWRRSTF;
/// Section 3.4.9 has PINRSTF at 0 in its table of bits, but table 3-1 has the
/// register reset to 0x0C00_0000.
const POWER_ON_FLAGS: u32 = PORRSTF | PINRSTF;

/// From PLLON, or the PLL's input being ready, to PLLRDY.
// TODO: measure on hardware. No document gives it.
const PLL_LOCK: Time = Time::from_us(100);

/// RCC's waits for the clock on PA1 to change, and for MCO and the LSI's net to
/// be low. Those for a ready flag have number 0.
const BYPASS_WAIT: u64 = 1;
const MCO_WAIT: u64 = 2;
const LSI_WAIT: u64 = 3;

/// MCO lets go of its signal with no clock.
const MCO_TRAITS: mco::Traits = mco::Traits { idle: Drive::HighZ, at_once: false };

/// The HSE's crystals and its start-up time: datasheet V1.8 table 3-10.
const HSE_CRYSTAL: Accepts = Accepts {
    hz: 4_000_000..=25_000_000,
    name: "the HSE",
    start_up: |_| Time::from_ms(2),
    missing: "the HSE on a board without an HSE crystal (RCC_CTLR HSEON)",
    driven: "the HSE while a GPIO port drives or pulls one of its pins (RCC_CTLR HSEON)",
    refused: "a crystal outside the HSE's 4 to 25 MHz (RCC_CTLR HSEON)",
};

/// The peripheral reset registers, sections 3.4.4 and 3.4.5, whose bits are in
/// the places of those of the clock enable registers.
const RESETS: [ResetRegister; 2] = [
    ResetRegister { offset: APB2PRSTR, enables: APB2PCENR, without: 0, ignored: 0, all: u32::MAX },
    ResetRegister { offset: APB1PRSTR, enables: APB1PCENR, without: 0, ignored: 0, all: u32::MAX },
];

/// The registers the model implements. The other enable registers are the
/// gates'.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTLR", offset: CTLR, reset: Some(CTLR_RESET | HSIRDY) },
    ModelledRegister { name: "CFGR0", offset: CFGR0, reset: Some(CFGR0_RESET) },
    ModelledRegister { name: "INTR", offset: INTR, reset: Some(0) },
    ModelledRegister { name: "APB2PRSTR", offset: APB2PRSTR, reset: Some(0) },
    ModelledRegister { name: "APB1PRSTR", offset: APB1PRSTR, reset: Some(0) },
    ModelledRegister { name: "AHBPCENR", offset: AHBPCENR, reset: Some(SRAMEN) },
    ModelledRegister { name: "RSTSCKR", offset: RSTSCKR, reset: Some(POWER_ON_FLAGS) },
];

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Refuse an access other than of a word. Sections 7.3.1 and 7.3.2 rule it out
/// for the ports and AFIO, and the manual says nothing of RCC and the flash
/// interface.
pub fn word_check(size: Size) -> Result<(), PeripheralFault> {
    match size {
        Size::Word => Ok(()),
        _ => refused("a byte or half-word access to a register that takes words"),
    }
}

/// The division factor of the AHB prescaler.
fn hpre(cfgr0: u32) -> u64 {
    match (cfgr0 & HPRE) >> 4 {
        n @ 0..=7 => u64::from(n) + 1,
        // 1000 to 1111 are 2, 4 and so on to 256, without a gap.
        n => 1 << (n - 7),
    }
}

/// The reset flags that a reset after `cause` sets.
// TODO: measure on hardware whether the internal resets set PINRSTF too.
fn flags(cause: Reset) -> u32 {
    match cause {
        Reset::PowerOn => POWER_ON_FLAGS,
        Reset::External => PINRSTF,
        Reset::Software => SFTRSTF,
        Reset::Watchdog => IWDGRSTF,
        Reset::WindowWatchdog => WWDGRSTF,
        Reset::LowPower => LPWRRSTF,
        // Nothing on the chip asks for another.
        _ => 0,
    }
}

/// A clock enable register and the gates behind its bits.
struct Enable {
    offset: u32,
    value: u32,
    gates: Vec<(u32, Gate)>,
}

struct Rcc {
    base: u32,
    names: Names,
    hsi: Hsi,
    /// RCC_CTLR but its ready flags and HSICAL.
    ctlr: u32,
    /// RCC_CFGR0 but SW and SWS.
    cfgr0: u32,
    /// The drivers of [`ADC_PRESCALER`].
    adc_prescaler: [DriverId; 5],
    /// The system clock in use, as SW and SWS show it.
    sw: u32,
    /// When the HSI is ready, while HSION is set.
    hsi_ready_at: Option<Time>,
    /// Until when HSIRDY stays set after HSION was last cleared.
    hsi_ready_until: Time,
    /// The HSE, once HSEON was set, with the crystal found then.
    hse: Option<Oscillator>,
    /// The clock that the HSE has in place of a crystal, if HSEBYP was set.
    bypass: Option<Bypass>,
    mco: Output,
    /// The LSI, for TIM1 to capture: see [`crate::gpio`].
    lsi: Output,
    /// How often SYSCLK has changed.
    sysclk_changes: u32,
    /// When PLLON was set, while it is.
    pll_since: Option<Time>,
    /// RCC_RSTSCKR but LSIRDY.
    rstsckr: u32,
    ready: Ready,
    /// The number of RCC's interrupt.
    irq: u32,
    enables: Vec<Enable>,
    resets: PeripheralResets,
}

/// Add RCC.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let adc_prescaler = ADC_PRESCALER.map(|signal| {
        let net = cx.signal(signal);
        // Nothing outside the chip loads the net.
        cx.sim.driver_add(net, Electrical::PLACEHOLDER)
    });
    let mco = Output::new(mco::MCO, MCO_WAIT, MCO_TRAITS, cx);
    let lsi = Output::new(mco::LSI, LSI_WAIT, mco::Traits::UNMEASURED, cx);
    let enable = |offset| {
        let gates = chip.gates.iter().filter(|gate| gate.register == offset);
        let gates = gates.map(|gate| (1 << gate.bit, cx.gate(&gate.peripheral))).collect();
        Enable { offset, value: 0, gates }
    };
    let &[irq] = description.interrupts.as_slice() else { panic!("RCC has one interrupt") };
    let mut rcc = Rcc {
        base: description.base,
        names: Names::new(description),
        hsi: cx.hsi,
        ctlr: CTLR_RESET,
        cfgr0: CFGR0_RESET,
        adc_prescaler,
        sw: HSI,
        hsi_ready_at: Some(Time::ZERO),
        hsi_ready_until: Time::ZERO,
        hse: None,
        bypass: None,
        mco,
        lsi,
        sysclk_changes: 0,
        pll_since: None,
        rstsckr: POWER_ON_FLAGS,
        ready: Ready::default(),
        irq,
        enables: [AHBPCENR, APB2PCENR, APB1PCENR].map(enable).into(),
        resets: PeripheralResets::with(chip, &RESETS),
    };
    rcc.enables_reset();
    let started = rcc.hclk(HSI, CFGR0_RESET).map(|rate| rate.nominal_hz);
    assert_eq!(started, Ok(chip.reset_hz), "the chip starts at the reset clock");
    cx.shared.hpre = hpre(CFGR0_RESET);
    cx.shared.clocks.hsi_ready_at = rcc.hsi_ready_at;
    cx.add(description, rcc);
}

impl Rcc {
    /// Every gate is closed after a reset, and SRAMEN is set.
    fn enables_reset(&mut self) {
        for enable in &mut self.enables {
            enable.value = if enable.offset == AHBPCENR { SRAMEN } else { 0 };
        }
    }

    /// The HSI's rate with HSITRIM as `ctlr` has it.
    fn hsi_rate(&self, ctlr: u32) -> Rate {
        let steps = i64::from((ctlr & HSITRIM) >> HSITRIM.trailing_zeros()) - 16;
        let hz = self.hsi.rate.hz.checked_add_signed(steps * HSITRIM_STEP_HZ);
        Rate { hz: hz.expect("the HSI is far faster than the steps"), ..self.hsi.rate }
    }

    /// The HSE's rate, while it has a crystal or a clock.
    fn hse_rate(&self) -> Rate {
        self.hse.as_ref().map_or(0, Oscillator::hz).into()
    }

    /// SYSCLK's rate with `sw` in use and `cfgr0`.
    fn sysclk(&self, sw: u32, cfgr0: u32) -> Rate {
        let input = match (sw, cfgr0 & PLLSRC) {
            (HSI, _) | (PLL, 0) => self.hsi_rate(self.ctlr),
            _ => self.hse_rate(),
        };
        if sw == PLL { input.derived(2 * input.nominal_hz) } else { input }
    }

    /// HCLK's rate with `sw` in use and `cfgr0`.
    fn hclk(&self, sw: u32, cfgr0: u32) -> Result<Rate, PeripheralFault> {
        let (sysclk, divider) = (self.sysclk(sw, cfgr0), hpre(cfgr0));
        if !sysclk.nominal_hz.is_multiple_of(divider) {
            return refused("an HCLK frequency that is not a whole number of hertz");
        }
        Ok(sysclk.derived(sysclk.nominal_hz / divider))
    }

    fn hsi_ready(&self, now: Time) -> bool {
        match self.hsi_ready_at {
            Some(at) => now >= at,
            None => now < self.hsi_ready_until,
        }
    }

    fn hse_ready(&self, now: Time) -> bool {
        self.hse.as_ref().is_some_and(|hse| hse.ready(now))
    }

    /// When the PLL has locked, while PLLON is set and it has an input:
    /// [`PLL_LOCK`] after both.
    fn pll_ready_at(&self) -> Option<Time> {
        let input = match self.cfgr0 & PLLSRC {
            0 => self.hsi_ready_at,
            _ => self.hse.as_ref().and_then(Oscillator::ready_at),
        };
        self.pll_since.zip(input).map(|(since, at)| since.max(at) + PLL_LOCK)
    }

    fn pll_ready(&self, now: Time) -> bool {
        self.pll_ready_at().is_some_and(|at| now >= at)
    }

    /// An edge of the clock on PA1, if SYSCLK is that clock with `sw` in use.
    fn bypass_edge(&self, sw: u32) -> Option<Time> {
        self.bypass.filter(|_| sw == HSE)?;
        self.hse.as_ref()?.ready_at()
    }

    /// The clock on MCO, if one, or a refusal if it is off.
    fn output(&self) -> Result<Option<Source>, PeripheralFault> {
        let (rate, ready) = match (self.cfgr0 & MCO) >> MCO.trailing_zeros() {
            0b100 => {
                let rate = self.sysclk(self.sw, self.cfgr0);
                return Ok(Some(match self.bypass_edge(self.sw) {
                    Some(edge) => Source::from_ready((rate, 1), edge),
                    None => Source::sysclk((rate, 1), self.sysclk_changes),
                }));
            }
            0b101 => (self.hsi_rate(self.ctlr), self.hsi_ready_at),
            0b110 => (self.hse_rate(), self.hse.as_ref().and_then(Oscillator::ready_at)),
            0b111 => (self.sysclk(PLL, self.cfgr0), self.pll_ready_at()),
            _ => return Ok(None),
        };
        match ready {
            Some(ready) => Ok(Some(Source::from_ready((rate, 1), ready))),
            None => refused("the clock output MCO of a clock that is off (RCC_CFGR0 MCO)"),
        }
    }

    /// Refuse a change of the clock on PA1 while HSEON is set, and have MCO and
    /// the LSI's net carry their clocks, as RCC is polled. The independent
    /// watchdog also has it polled as it starts the LSI.
    fn clocks_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some(bypass) = self.bypass.filter(|_| self.ctlr & HSEON != 0) {
            bypass.check(cx.nets)?;
            if let Some(waker) = &self.ready.waker {
                bypass.watch(BYPASS_WAIT, waker, cx);
            }
        }
        let source = self.output()?;
        self.mco.follow(source, self.ready.waker.as_ref(), cx);
        let lsi = &cx.shared::<Shared>().lsi;
        let source = lsi.ready_at().map(|ready| Source::from_ready((lsi.hz().into(), 1), ready));
        self.lsi.follow(source, self.ready.waker.as_ref(), cx);
        Ok(())
    }

    /// Set HCLK to what `sw` and `cfgr0` make of the clocks, for which SYSCLK
    /// has `changed` or not, or refuse it.
    fn hclk_switch(
        &mut self,
        sw: u32,
        cfgr0: u32,
        changed: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let hclk = self.hclk(sw, cfgr0)?;
        let edge = self.bypass_edge(sw);
        let shared = cx.shared_mut::<Shared>();
        let is_new = hclk != shared.clocks.rate();
        shared.clocks.hclk_set(hclk)?;
        shared.hpre = hpre(cfgr0);
        match edge {
            Some(edge) if is_new || changed => cx.clock_switch(cx.cycle + 1, hclk, edge),
            None if is_new => cx.frequency_set(cx.cycle, hclk),
            _ => {}
        }
        self.sysclk_changes += u32::from(changed);
        Ok(())
    }

    /// Set the flags of RCC_INTR that are due.
    fn flags_update(&mut self, cx: &mut BusCx) {
        let lsi = cx.shared::<Shared>().lsi.ready_at();
        let hse = self.hse.as_ref().and_then(Oscillator::ready_at);
        let (hsi, pll) = (self.hsi_ready_at, self.pll_ready_at());
        let ready_at = |flag| match flag {
            LSIRDYF => lsi,
            HSIRDYF => hsi,
            HSERDYF => hse,
            PLLRDYF => pll,
            _ => None,
        };
        self.ready.update(ready_at, cx);
    }

    /// Whether SYSCLK or the PLL runs from `source`, the HSI or the HSE, with
    /// PLLON as `ctlr` has it.
    fn is_needed(&self, source: u32, ctlr: u32) -> bool {
        let of_pll = if self.cfgr0 & PLLSRC == 0 { HSI } else { HSE };
        self.sw == source || ctlr & PLLON != 0 && of_pll == source
    }

    fn register(&self, offset: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let bit = |bit, set| if set { bit } else { 0 };
        Ok(match offset {
            CTLR => {
                self.ctlr
                    | bit(HSIRDY, self.hsi_ready(now))
                    | bit(HSERDY, self.hse_ready(now))
                    | bit(PLLRDY, self.pll_ready(now))
            }
            CFGR0 => self.cfgr0 | self.sw << 2 | self.sw,
            INTR => self.ready.register(),
            RSTSCKR => self.rstsckr | bit(LSIRDY, cx.shared::<Shared>().lsi.ready(now)),
            _ => {
                let enable = self.enables.iter().find(|enable| enable.offset == offset);
                let value = enable.map(|enable| enable.value).or(self.resets.read(offset));
                return value.ok_or_else(|| self.names.no_model(offset));
            }
        })
    }

    /// Take a new RCC_CTLR, section 3.4.1. Its ready flags and HSICAL are
    /// read-only.
    fn ctlr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CTLR_BITS != 0 {
            return refused("setting a reserved bit in RCC_CTLR");
        }
        if (value ^ self.ctlr) & HSEBYP != 0 && self.ctlr & HSEON != 0 {
            return refused("a change of RCC_CTLR's HSEBYP while HSEON is set");
        }
        let ctlr = value & (HSION | HSITRIM | HSEON | HSEBYP | CSSON | PLLON);
        let (starts, stops) = (ctlr & !self.ctlr, self.ctlr & !ctlr);
        if stops & PLLON != 0 && self.sw == PLL {
            return refused("clearing PLLON while the PLL is SYSCLK");
        }
        if ctlr & HSION == 0 && self.is_needed(HSI, ctlr) {
            return refused("HSION clear while SYSCLK or the PLL runs from the HSI");
        }
        if ctlr & HSEON == 0 && self.is_needed(HSE, ctlr) {
            return refused("HSEON clear while SYSCLK or the PLL runs from the HSE");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if starts & HSION != 0 && self.hsi_ready(now) {
            return refused("setting RCC_CTLR's HSION again before HSIRDY drops");
        }
        if starts & HSEON != 0 {
            self.hse_find(ctlr & HSEBYP != 0, now, cx)?;
        }
        if (starts | stops) & HSEON != 0
            && let Some(hse) = &mut self.hse
        {
            hse.request(Requester::Rcc, ctlr & HSEON != 0, now);
            // AFIO sees from it whether the HSE needs its pins.
            cx.shared_mut::<Shared>().hse = self.hse.clone().filter(|_| ctlr & HSEON != 0);
        }
        if starts & HSION != 0 {
            self.hsi_ready_at = Some(now + self.hsi.start_up);
        } else if stops & HSION != 0 {
            if self.hsi_ready(now) {
                // "After the HSION bit is cleared to 0, it takes 6 HSI cycles
                // for the bit to be cleared to 0."
                let cycles = Time::from_ps(6_000_000_000_000 / self.hsi_rate(self.ctlr).hz);
                self.hsi_ready_until = now + cycles;
            }
            self.hsi_ready_at = None;
        }
        if starts & PLLON != 0 {
            self.pll_since = Some(now);
        } else if stops & PLLON != 0 {
            self.pll_since = None;
        }
        // The flash is programmed on the HSI.
        cx.shared_mut::<Shared>().clocks.hsi_ready_at = self.hsi_ready_at;
        let old = self.sysclk(self.sw, self.cfgr0);
        self.ctlr = ctlr;
        let trimmed = old != self.sysclk(self.sw, self.cfgr0);
        self.hclk_switch(self.sw, self.cfgr0, trimmed, cx)
    }

    /// Find the HSE's crystal, or its clock if it is `bypassed`, for setting
    /// HSEON at `now`.
    fn hse_find(
        &mut self,
        bypassed: bool,
        now: Time,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.hse_ready(now) {
            return refused("setting RCC_CTLR's HSEON again before HSERDY drops");
        }
        let shared = cx.shared::<Shared>();
        // Section 7.3.2.1, PA1PA2_RM: "set to 1 when connected to an external
        // crystal pin". WCH's start-up code sets it before HSEON, but ch32fun's
        // leaves it clear.
        // TODO: check on hardware whether the HSE starts without it.
        if shared.inputs[&'A'].reserved[1] != Some(Taken::Hse) {
            return refused("the HSE while PA1 and PA2 are GPIO pins (AFIO_PCFR1 PA1PA2_RM)");
        }
        if bypassed {
            let pin = shared.hse_input.as_ref();
            // TODO: measure on hardware when HSERDY rises. The model takes the
            // first rising edge.
            let clock = (&HSE_CRYSTAL.hz, 1);
            let (clock, hse, finding) = bypass::find(pin, &shared.inputs, cx.nets, clock, now)?;
            finding.into_iter().for_each(|finding| cx.report(finding));
            (self.hse, self.bypass) = (Some(hse), Some(clock));
            return Ok(());
        }
        let (hse, findings) = HSE_CRYSTAL.find(shared.hse_pins.as_ref(), cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        (self.hse, self.bypass) = (Some(hse), None);
        Ok(())
    }

    /// Take a new RCC_CFGR0, section 3.4.2.
    fn cfgr0_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(SW | SWS | HPRE | ADCPRE | PLLSRC | MCO) != 0 {
            return refused("setting a reserved bit in RCC_CFGR0");
        }
        if (value ^ self.cfgr0) & PLLSRC != 0 && self.ctlr & PLLON != 0 {
            return refused("a change of RCC_CFGR0's PLLSRC while PLLON is set");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let sw = value & SW;
        let is_ready = match sw {
            HSI => self.hsi_ready_at.is_some_and(|at| now >= at),
            HSE => self.ctlr & HSEON != 0 && self.hse_ready(now),
            PLL => self.pll_ready(now),
            _ => return refused("SW = 11 in RCC_CFGR0, which is not available"),
        };
        if sw != self.sw && !is_ready {
            return refused("a system clock that is not ready (RCC_CFGR0 SW)");
        }
        let cfgr0 = value & (HPRE | ADCPRE | PLLSRC | MCO);
        let sysclk = self.sysclk(sw, cfgr0);
        sysclk_check(sysclk.nominal_hz, cx.shared::<Shared>().clocks.flash_latency())?;
        self.hclk_switch(sw, cfgr0, sw != self.sw, cx)?;
        (self.sw, self.cfgr0) = (sw, cfgr0);
        self.adc_tell(cx);
        Ok(())
    }

    /// Drive [`ADC_PRESCALER`] as RCC_CFGR0 has the bits.
    fn adc_tell(&self, cx: &mut BusCx) {
        for (bit, driver) in self.adc_prescaler.into_iter().enumerate() {
            let is_set = self.cfgr0 >> (ADCPRE.trailing_zeros() as usize + bit) & 1 != 0;
            cx.drive(driver, if is_set { Drive::High } else { Drive::Low });
        }
    }

    /// Take a write to RCC_INTR, section 3.4.3.
    fn intr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if value & !(FLAGS | READY_ENABLES | CLEARS) != 0 {
            return refused("setting a reserved bit in RCC_INTR");
        }
        self.ready.write(value, cx.clock.time_of_edge(cx.cycle));
        Ok(())
    }

    /// Take a write to RCC_RSTSCKR, section 3.4.9. Its flags and LSIRDY are
    /// read-only.
    // TODO: measure on hardware whether RMVF stays set, and what that does. The
    // manual has it as a bit that can be read and written. It reads 0 here.
    fn rstsckr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(RESET_FLAGS | RMVF | LSIRDY | LSION) != 0 {
            return refused("setting a reserved bit in RCC_RSTSCKR");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        cx.shared_mut::<Shared>().lsi.request(Requester::Rcc, value & LSION != 0, now);
        let flags = if value & RMVF != 0 { 0 } else { self.rstsckr & RESET_FLAGS };
        self.rstsckr = flags | value & LSION;
        Ok(())
    }

    /// Go into Standby mode, which stops the oscillators and the PLL. The HSI
    /// is the system clock from here on, so that HCLK is right as the chip
    /// wakes.
    fn stop(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.ready.is_waiting() {
            return refused(
                "Standby mode before a clock is ready whose interrupt RCC_INTR enables",
            );
        }
        if self.cfgr0 & MCO_ON != 0 {
            // TODO: measure on hardware what PC4 does then.
            return refused("Standby mode with a clock on the output MCO (RCC_CFGR0 MCO)");
        }
        self.hclk_switch(HSI, self.cfgr0, self.sw != HSI, cx)?;
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.hsi_ready_at = None;
        shared.hse = None;
        let now = cx.clock.time_of_edge(cx.cycle);
        if let Some(hse) = &mut self.hse {
            hse.request(Requester::Rcc, false, now);
        }
        // Section 3.4.1 has hardware set HSION as the chip wakes, and clear
        // HSEON and PLLON as it goes into Standby mode.
        self.ctlr = self.ctlr & (HSITRIM | HSEBYP | CSSON) | HSION;
        self.sw = HSI;
        (self.hsi_ready_at, self.pll_since) = (None, None);
        Ok(())
    }

    /// Wake from Standby mode. The HSI is ready before the core runs.
    fn wake(&mut self, cx: &mut BusCx) {
        let ready = cx.clock.time_of_edge(cx.cycle) + self.hsi.start_up;
        self.hsi_ready_at = Some(ready);
        cx.shared_mut::<Shared>().clocks.hsi_ready_at = self.hsi_ready_at;
        self.ready.flag_skip(HSIRDYF, ready);
    }

    /// Take a new value of the enable register at `offset`.
    fn enable_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(enable) = self.enables.iter_mut().find(|enable| enable.offset == offset) else {
            return Err(self.names.no_model(offset));
        };
        let value = if offset == APB2PCENR { value & !IOPBEN } else { value };
        let other = if offset == AHBPCENR { SRAMEN } else { 0 };
        if value & other != other && value & !other != 0 {
            return refused(
                "the DMA with the SRAM's clock stopped in Sleep mode (RCC_AHBPCENR SRAMEN)",
            );
        }
        if value & !enable.gates.iter().fold(other, |bits, (bit, _)| bits | bit) != 0 {
            return refused("setting a reserved bit in an RCC clock enable register");
        }
        let gates = enable.gates.iter().map(|&(bit, gate)| (gate, value & bit != 0));
        gate::switch(&gates.collect::<Vec<_>>(), cx)?;
        enable.value = value;
        Ok(())
    }
}

impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        word_check(size)?;
        self.flags_update(cx);
        self.register(addr - self.base, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        word_check(size)?;
        self.flags_update(cx);
        match addr - self.base {
            CTLR => self.ctlr_write(value, cx),
            CFGR0 => self.cfgr0_write(value, cx),
            INTR => self.intr_write(value, cx),
            offset @ (APB2PRSTR | APB1PRSTR) => self.resets.write(offset, value, cx),
            RSTSCKR => self.rstsckr_write(value, cx),
            offset => self.enable_write(offset, value, cx),
        }?;
        // The write may have started a clock whose flag is enabled, or stopped
        // the one on MCO.
        self.flags_update(cx);
        self.output().map(|_| ())
    }
}

impl Peripheral for Rcc {
    fn poll(&mut self, cx: &mut BusCx) {
        self.flags_update(cx);
        if let Err(fault) = self.clocks_follow(cx) {
            cx.fault(fault);
        }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.flags_update(cx);
        match mode {
            Some(_) => self.stop(cx)?,
            None => self.wake(cx),
        }
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.ready.is_requested()) << self.irq
    }

    fn waker_set(&mut self, waker: Waker) {
        self.ready.waker = Some(waker);
    }

    /// The registers go back to their reset values, but for the reset flags
    /// (section 3.2.2), which only a power reset clears. The clock and the
    /// gates are shared, and the chip puts those back itself.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let old = if cause == Reset::PowerOn { 0 } else { self.rstsckr & RESET_FLAGS };
        self.rstsckr = old | flags(cause);
        (self.ctlr, self.cfgr0, self.sw) = (CTLR_RESET, CFGR0_RESET, HSI);
        self.mco.reset(cx);
        self.lsi.reset(cx);
        self.bypass = None;
        self.adc_tell(cx);
        (self.hsi_ready_at, self.hsi_ready_until) = (Some(Time::ZERO), Time::ZERO);
        cx.shared_mut::<Shared>().clocks.hsi_ready_at = self.hsi_ready_at;
        (self.hse, self.pll_since) = (None, None);
        self.ready.reset();
        self.enables_reset();
        self.resets.reset();
        Ok(())
    }
}

#[cfg(test)]
mod clock_tests;
#[cfg(test)]
mod tests;
