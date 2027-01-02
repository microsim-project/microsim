//! The kernel clocks that RCC_CCIPR1 to RCC_CCIPR3 of the STM32U5 select.
//!
//! They are for the U(S)ARTs, LPUART1, the SPIs, the I2Cs, the OCTOSPIs, the
//! HSPI, the LTDC, the FDCAN, the SDMMCs, the SAIs, the MDF, the ADF and the
//! LPTIMs: RM0456 rev 7 sections 11.8.46 to 11.8.48.
//!
//! The first four run from the PCLK of their APB, SYSCLK, the HSI16, and the
//! LSE or MSIK. Both OCTOSPIs run from SYSCLK, MSIK, or the output Q of PLL1 or
//! PLL2. The HSPI runs from SYSCLK, the output Q of PLL1 or PLL2, or the output
//! R of PLL3, the LTDC from the output R of PLL3 or PLL2, and the FDCAN from
//! the HSE, the output Q of PLL1 or the output P of PLL2. The SDMMC runs from
//! the output P of PLL1 or from ICLK, which is the HSI48, MSIK, or the output Q
//! of PLL1 or PLL2 in turn. The SAI runs from the output P of a PLL or from the
//! HSI16, and the MDF and the ADF from HCLK, the output P of PLL1, the output Q
//! of PLL3 or MSIK. The clock on the pin AUDIOCLK, which all three can have
//! too, has no model, and is never ready.
//!
//! A peripheral may be clocked in RCC only while the clock it is on is ready,
//! and while it is, that clock may not be switched off or change its frequency,
//! but for PCLK and SYSCLK, which the peripheral follows. Nor may its selection
//! change while its clock is enabled, or while the peripheral runs. In Stop
//! mode the HSI16, MSIK, the HSI48, the HSE and the PLLs go off, and a
//! peripheral that was idle on one waits after it until that clock is ready
//! again, which may need the firmware to switch it on. A write to the
//! peripheral before that is refused. The LSE reaches peripherals with LSESYSEN
//! set, once LSESYSRDY is (section 11.4.7).
//!
//! An LPTIM runs from MSIK, or LPTIM2 from PCLK1, the LSI, the HSI16 or the
//! LSE. It counts the edges of its clock itself, as [`Counted`] has them, and
//! what holds for the others while they are clocked holds for it while it is
//! enabled.
//!
//! The ADCs and the DAC share one selection, with the output R of PLL2 and the
//! HSE besides (section 11.4.13). They count its edges as [`AdcDac`] has them.
//!
//! In Stop 0 to Stop 2, a U(S)ART or LPUART1 with UESM set works on the LSE,
//! which runs on, or on the HSI16 or MSIK, which runs while a peripheral asks
//! for it or RCC_CR's HSIKERON or MSIKERON keeps it on (section 11.4.24). Those
//! of the SmartRun domain need their AMEN bit in RCC_SRDAMR, and only they work
//! in Stop 2 (table 116). One that asks for its clock while the oscillator is
//! off after the wake-up is a fault, as the manual has that for Stop mode only.
// TODO: measure on hardware: a request for the HSI16 or MSIK in Run mode, and
// whether HSIKERON and MSIKERON have a kernel clock there without HSION and
// MSIKON.
// TODO: measure on hardware what a change of the selection does while the
// peripheral's clock is enabled, but the peripheral is off.

use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use super::{RESERVED, refused};
use crate::gate::{self, Gate};
use crate::oscillator::Oscillator;
use crate::u5::State;
use crate::{Context, Shared};

/// The values of RCC_CCIPR1 to RCC_CCIPR3.
pub type Ccipr = [u32; 3];

/// PWR_CR1's LPMS for Stop 2 mode.
const STOP_2: u32 = 2;

/// A clock that peripherals run from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Pclk,
    Sysclk,
    Hsi16,
    Lse,
    Lsi,
    Msik,
    /// The one that ICLKSEL selects.
    Iclk,
    Hsi48,
    /// The output P of PLL1.
    Pll1P,
    /// The output Q of PLL1.
    Pll1Q,
    Pll2Q,
    /// The output P of PLL2.
    Pll2P,
    Pll3P,
    Pll3Q,
    Pll3R,
    /// The clock on the pin AUDIOCLK, which has no model.
    Audioclk,
    /// The output R of PLL2.
    Pll2R,
    Hse,
}

/// The clocks of a peripheral, by the values of its field.
const WITH_LSE: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Lse];
const WITH_MSIK: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Msik];
const LPTIM: &[Source] = &[Source::Msik, Source::Lsi, Source::Hsi16, Source::Lse];
const LPTIM_ON_PCLK: &[Source] = &[Source::Pclk, Source::Lsi, Source::Hsi16, Source::Lse];
const OCTOSPI: &[Source] = &[Source::Sysclk, Source::Msik, Source::Pll1Q, Source::Pll2Q];
const HSPI: &[Source] = &[Source::Sysclk, Source::Pll1Q, Source::Pll2Q, Source::Pll3R];
const LTDC: &[Source] = &[Source::Pll3R, Source::Pll2R];
const FDCAN: &[Source] = &[Source::Hse, Source::Pll1Q, Source::Pll2P];
const SAI: &[Source] =
    &[Source::Pll2P, Source::Pll3P, Source::Pll1P, Source::Audioclk, Source::Hsi16];
/// `Pclk` is HCLK here.
const MODULATOR: &[Source] =
    &[Source::Pclk, Source::Pll1P, Source::Pll3Q, Source::Audioclk, Source::Msik];
const SDMMC: &[Source] = &[Source::Iclk, Source::Pll1P];
const LPUART: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Lse, Source::Msik];

/// A peripheral whose kernel clock RCC selects.
#[derive(Debug)]
pub struct Selection {
    peripheral: &'static str,
    /// The index of the register in [`Ccipr`], and the field in it.
    register: usize,
    field: u32,
    clocks: &'static [Source],
}

const fn selection(
    peripheral: &'static str,
    register: usize,
    field: u32,
    clocks: &'static [Source],
) -> Selection {
    Selection { peripheral, register, field, clocks }
}

const SELECTIONS: &[Selection] = &[
    selection("USART1", 0, 0b11, WITH_LSE),
    selection("USART2", 0, 0b11 << 2, WITH_LSE),
    selection("USART3", 0, 0b11 << 4, WITH_LSE),
    selection("UART4", 0, 0b11 << 6, WITH_LSE),
    selection("UART5", 0, 0b11 << 8, WITH_LSE),
    selection("I2C1", 0, 0b11 << 10, WITH_MSIK),
    selection("I2C2", 0, 0b11 << 12, WITH_MSIK),
    selection("I2C4", 0, 0b11 << 14, WITH_MSIK),
    selection("SPI2", 0, 0b11 << 16, WITH_MSIK),
    selection("SPI1", 0, 0b11 << 20, WITH_MSIK),
    selection("FDCAN1", 0, 0b11 << 24, FDCAN),
    selection("MDF1", 1, 0b111, MODULATOR),
    selection("OCTOSPI1", 1, 0b11 << 20, OCTOSPI),
    selection("OCTOSPI2", 1, 0b11 << 20, OCTOSPI),
    selection("HSPI1", 1, 0b11 << 22, HSPI),
    selection("LTDC", 1, 1 << 18, LTDC),
    selection("SAI1", 1, 0b111 << 5, SAI),
    selection("SAI2", 1, 0b111 << 8, SAI),
    selection("USART6", 1, 0b11 << 16, WITH_LSE),
    selection("I2C5", 1, 0b11 << 24, WITH_MSIK),
    selection("I2C6", 1, 0b11 << 26, WITH_MSIK),
    selection("SDMMC1", 1, 1 << 14, SDMMC),
    selection("SDMMC2", 1, 1 << 14, SDMMC),
    selection("LPUART1", 2, 0b111, LPUART),
    selection("SPI3", 2, 0b11 << 3, WITH_MSIK),
    selection("I2C3", 2, 0b11 << 6, WITH_MSIK),
    selection("ADF1", 2, 0b111 << 16, MODULATOR),
];

const LPTIMS: &[Selection] = &[
    selection("LPTIM2", 0, 0b11 << 18, LPTIM_ON_PCLK),
    selection("LPTIM1", 2, 0b11 << 10, LPTIM),
    selection("LPTIM3", 2, 0b11 << 8, LPTIM),
    selection("LPTIM4", 2, 0b11 << 8, LPTIM),
];

/// ICLKSEL, the clock that the SDMMC may share with the USB.
const ICLK: Selection =
    selection("ICLK", 0, 0b11 << 26, &[Source::Hsi48, Source::Pll2Q, Source::Pll1Q, Source::Msik]);

/// ADCDACSEL, the kernel clock of the ADCs and the DAC, where `Pclk` is HCLK.
pub const ADC_DAC: Selection = selection(
    "DAC1",
    2,
    0b111 << 12,
    &[Source::Pclk, Source::Sysclk, Source::Pll2R, Source::Hse, Source::Hsi16, Source::Msik],
);
/// DAC1SEL, the clock of the DAC's sample and hold mode.
pub const DAC_HOLD: Selection = selection("DAC1", 2, 1 << 15, &[Source::Lse, Source::Lsi]);

/// The selection of the LPTIM `name`.
pub fn lptim(name: &str) -> &'static Selection {
    LPTIMS.iter().find(|selection| selection.peripheral == name).expect("RCC knows the LPTIMs")
}

/// The clocks whose edges the LPTIMs, the ADCs and the DAC count, as RCC
/// publishes them, and those that do. The LSI is in [`Shared::lsi`].
#[derive(Clone, Debug, Default)]
pub struct Counted {
    pub ccipr: Ccipr,
    pub hsi16: Option<Oscillator>,
    pub msik: Option<Oscillator>,
    /// The LSE, and when LSESYSRDY is set.
    pub lse: Option<(Oscillator, Time)>,
    /// The output R of PLL2, and what it divides the VCO by.
    pub pll2_r: Option<(Oscillator, u64)>,
    pub hse: Option<Oscillator>,
    users: Vec<(Gate, Source)>,
}

impl Counted {
    /// The peripheral behind `gate` counts the edges of `source` from now on.
    pub fn user_add(&mut self, gate: Gate, source: Source) {
        self.users.push((gate, source));
    }

    /// Whether a peripheral counts the edges of `source`.
    pub fn has_user(&self, source: Source) -> bool {
        self.users.iter().any(|user| user.1 == source)
    }

    /// It no longer does.
    pub fn user_remove(&mut self, gate: Gate) {
        self.users.retain(|user| user.0 != gate);
    }
}

/// The oscillator `source`, if it is ready at `now` for a peripheral to count.
pub fn counted(source: Source, now: Time, shared: &Shared) -> Option<&Oscillator> {
    let clocks = &shared.u5.counted;
    match source {
        Source::Hsi16 => ready(clocks.hsi16.as_ref(), now),
        Source::Msik => ready(clocks.msik.as_ref(), now),
        Source::Lsi => ready(Some(&shared.lsi), now),
        Source::Lse => clocks.lse.as_ref().filter(|(_, at)| now >= *at).map(|(lse, _)| lse),
        Source::Pll2R => ready(clocks.pll2_r.as_ref().map(|(pll, _)| pll), now),
        Source::Hse => ready(clocks.hse.as_ref(), now),
        Source::Pclk
        | Source::Sysclk
        | Source::Iclk
        | Source::Hsi48
        | Source::Pll1P
        | Source::Pll1Q
        | Source::Pll2Q
        | Source::Pll2P
        | Source::Pll3P
        | Source::Pll3Q
        | Source::Pll3R
        | Source::Audioclk => None,
    }
}

/// The kernel clock of the ADCs and the DAC, whose edges they count.
#[derive(Clone, Debug)]
pub enum AdcDac {
    Hclk,
    /// SYSCLK, with this many edges for each of HCLK. Edge 0 of both is the
    /// same.
    Sysclk(u64),
    /// Another, counted from when it was ready.
    Own(Oscillator),
}

impl AdcDac {
    /// The clock that ADCDACSEL selects, if it is.
    pub fn source(shared: &Shared) -> Source {
        ADC_DAC.source(&shared.u5.counted.ccipr).expect("RCC refuses a reserved selection")
    }

    /// That clock, or `None` if it does not run at `time`.
    pub fn at(time: Time, shared: &Shared) -> Option<AdcDac> {
        match AdcDac::source(shared) {
            Source::Pclk => Some(AdcDac::Hclk),
            Source::Sysclk => Some(AdcDac::Sysclk(shared.hpre)),
            source => counted(source, time, shared).cloned().map(AdcDac::Own),
        }
    }

    /// The time of edge `edge`.
    pub fn edge(&self, edge: u64, cx: &BusCx) -> Time {
        match self {
            AdcDac::Hclk => cx.clock.time_of_edge(edge),
            AdcDac::Sysclk(many) => {
                let before = cx.clock.time_of_edge(edge / many);
                let period = cx.clock.time_of_edge(edge / many + 1) - before;
                before + Time::from_ps(period.as_ps() * (edge % many) / many)
            }
            AdcDac::Own(clock) => clock.edge(edge).expect("it runs"),
        }
    }

    /// The first edge at or after `time`.
    pub fn edge_at_or_after(&self, time: Time, cx: &BusCx) -> u64 {
        match self {
            AdcDac::Hclk => cx.clock.edge_at_or_after(time),
            AdcDac::Sysclk(many) => {
                let last = cx.clock.edge_at_or_after(time) * many;
                let edges = last.saturating_sub(many - 1)..last;
                edges.into_iter().find(|&edge| self.edge(edge, cx) >= time).unwrap_or(last)
            }
            AdcDac::Own(clock) => clock.edge_at_or_after(time).expect("it runs"),
        }
    }

    pub fn hz(&self, cx: &BusCx) -> u64 {
        match self {
            AdcDac::Hclk => cx.clock.hz(),
            AdcDac::Sysclk(many) => cx.clock.hz() * many,
            AdcDac::Own(clock) => clock.hz(),
        }
    }
}

impl Selection {
    /// The clock that `ccipr` selects, or `None` for a reserved value.
    pub fn source(&self, ccipr: &Ccipr) -> Option<Source> {
        let value = (ccipr[self.register] & self.field) >> self.field.trailing_zeros();
        match self.clocks.get(value as usize)? {
            Source::Iclk => ICLK.source(ccipr),
            &source => Some(source),
        }
    }
}

/// The clocks that are ready, but for PCLK and SYSCLK, which always are.
pub struct Ready<'a> {
    pub hsi16: Option<&'a Oscillator>,
    pub lse: Option<&'a Oscillator>,
    pub msik: Option<&'a Oscillator>,
    pub hse: Option<&'a Oscillator>,
    pub hsi48: Option<&'a Oscillator>,
    /// The outputs of the PLLs.
    pub plls: Vec<(Source, Oscillator)>,
}

impl Ready<'_> {
    /// `source` as the clock of a peripheral's domain, with its edges counted
    /// from its ready flag's rise. `None` if it is not ready.
    fn kernel(&self, source: Source) -> Option<gate::Kernel> {
        let clock = match source {
            Source::Pclk => return Some(gate::Kernel::Pclk),
            Source::Sysclk => return Some(gate::Kernel::Sysclk),
            Source::Hsi16 => self.hsi16?,
            Source::Lse => self.lse?,
            Source::Msik => self.msik?,
            Source::Hse => self.hse?,
            Source::Hsi48 => self.hsi48?,
            Source::Audioclk => return None,
            Source::Pll1P
            | Source::Pll1Q
            | Source::Pll2Q
            | Source::Pll2P
            | Source::Pll2R
            | Source::Pll3P
            | Source::Pll3Q
            | Source::Pll3R => &self.plls.iter().find(|(output, _)| *output == source)?.1,
            Source::Lsi => unreachable!("only LPTIMs and the DAC run from it"),
            Source::Iclk => unreachable!("`Selection::source` gives the one that it is"),
        };
        let (hz, phase) = (clock.hz(), clock.ready_at()?);
        Some(gate::Kernel::Own(OscillatorSource::Phased { hz, phase, lead: None }))
    }
}

/// `clock`, if it runs and is ready at `now`.
pub fn ready(clock: Option<&Oscillator>, now: Time) -> Option<&Oscillator> {
    clock.filter(|clock| clock.ready_at().is_some_and(|at| now >= at))
}

/// The bit in RCC_SRDAMR of a peripheral of the SmartRun domain (section
/// 11.8.45).
pub fn autonomous(peripheral: &str) -> Option<u32> {
    match peripheral {
        "SPI3" => Some(1 << 5),
        "LPUART1" => Some(1 << 6),
        "I2C3" => Some(1 << 7),
        "LPTIM1" => Some(1 << 11),
        "LPTIM3" => Some(1 << 12),
        "LPTIM4" => Some(1 << 13),
        "RTC" => Some(1 << 21),
        "ADC4" => Some(1 << 25),
        "LPGPIO1" => Some(1 << 26),
        "DAC1" => Some(1 << 27),
        "LPDMA1" => Some(1 << 28),
        "ADF1" => Some(1 << 29),
        _ => None,
    }
}

/// The peripherals whose kernel clocks RCC selects, by their gates.
pub struct Kernels {
    /// Those with an oscillator each.
    clocked: Vec<(Gate, &'static Selection)>,
    lptims: Vec<(Gate, &'static Selection)>,
    /// The ADCs, ADC4 first and ADC2 [`Gate::ALWAYS_ON`] without one, and the
    /// DAC, which count the edges of [`ADC_DAC`] and [`DAC_HOLD`].
    adcs: [Gate; 3],
    dac: Gate,
}

impl Kernels {
    /// Those of the chip. The gates of all but the LPTIMs then have an
    /// oscillator each.
    pub fn new(cx: &mut Context) -> Kernels {
        let gates_of = |selections: &'static [Selection]| -> Vec<_> {
            let gates =
                selections.iter().map(|selection| (cx.gate(selection.peripheral), selection));
            gates.filter(|&(gate, _)| gate != Gate::ALWAYS_ON).collect()
        };
        let (clocked, lptims) = (gates_of(SELECTIONS), gates_of(LPTIMS));
        cx.shared.selected.extend(clocked.iter().map(|&(gate, _)| gate));
        Kernels {
            clocked,
            lptims,
            adcs: ["ADC4", "ADC1", "ADC2"].map(|name| cx.gate(name)),
            dac: cx.gate("DAC1"),
        }
    }

    /// Whether a peripheral that `ccipr` puts on `source` is clocked in RCC, or
    /// an LPTIM counts its edges.
    pub fn is_used(&self, source: Source, ccipr: &Ccipr, cx: &BusCx) -> bool {
        let Shared { gates, u5: State { counted, .. }, .. } = cx.shared::<Shared>();
        let is_on = |(gate, selection): &(Gate, &Selection)| {
            gates.is_on(*gate) && selection.source(ccipr) == Some(source)
        };
        self.clocked.iter().any(is_on) || counted.has_user(source)
    }

    /// Check a change of the registers from `old` to `new`.
    pub fn check(&self, old: &Ccipr, new: &Ccipr, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Shared { gates, u5: State { counted, .. }, .. } = cx.shared::<Shared>();
        for (gate, selection) in &self.lptims {
            let is_enabled = counted.users.iter().any(|user| user.0 == *gate);
            if is_enabled && selection.source(new) != selection.source(old) {
                return refused(
                    "a change of an LPTIM's kernel clock in RCC_CCIPR while it is enabled",
                );
            }
        }
        if ADC_DAC.source(new).is_none() {
            return refused(RESERVED);
        }
        for selection in [ADC_DAC, DAC_HOLD] {
            let used = |source| {
                let mut gates = self.adcs.iter().chain([&self.dac]);
                gates.any(|&gate| counted.users.contains(&(gate, source)))
            };
            if selection.source(old).is_some_and(used)
                && selection.source(new) != selection.source(old)
            {
                return refused(
                    "a change of a clock of the ADCs or the DAC in RCC_CCIPR3 while it is in use",
                );
            }
        }
        for (gate, selection) in &self.clocked {
            if selection.source(new).is_none() {
                return refused(RESERVED);
            }
            if gates.is_on(*gate) && selection.source(new) != selection.source(old) {
                return refused(
                    "a change of a kernel clock in RCC_CCIPR while the peripheral's clock is \
                     enabled in RCC",
                );
            }
        }
        Ok(())
    }

    /// Give the peripherals among `gates` that these open the clocks that
    /// `ccipr` selects. Refuses one that is not `ready`, and changes nothing.
    pub fn open(
        &self,
        gates: &[(Gate, bool)],
        ccipr: &Ccipr,
        ready: &Ready,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        let opens = |gate| gates.contains(&(gate, true)) && !shared.gates.is_on(gate);
        let mut opened = Vec::new();
        for (gate, selection) in self.clocked.iter().filter(|(gate, _)| opens(*gate)) {
            let source = selection.source(ccipr).expect("RCC refuses a reserved selection");
            let Some(kernel) = ready.kernel(source) else {
                return refused(
                    "the clock of a peripheral whose kernel clock (RCC_CCIPR) is off or not ready",
                );
            };
            opened.push((*gate, kernel));
        }
        for (gate, kernel) in opened {
            shared.gates.kernel_set(gate, kernel);
        }
        Ok(())
    }

    /// Have the peripherals that are clocked in RCC follow the HSI16, MSIK, the
    /// HSI48, the HSE and the PLLs, which go off in Stop mode, with `clocks`
    /// those that run: each has its clock from when it is ready, and none while
    /// it is off.
    pub fn follow(&self, ccipr: &Ccipr, clocks: &Ready, cx: &mut BusCx) {
        for &(gate, selection) in &self.clocked {
            let source = selection.source(ccipr);
            let Some(source) = source else { continue };
            if matches!(source, Source::Pclk | Source::Sysclk | Source::Lse) {
                continue;
            }
            let kernel = clocks.kernel(source).unwrap_or(gate::Kernel::Off);
            // One that works in Stop mode does while the chip wakes too.
            if cx.shared::<Shared>().oscillators_stopped {
                let works = cx.shared::<Shared>().gates.in_stop(gate).works;
                let clock = Some(kernel).filter(|&kernel| works && kernel != gate::Kernel::Off);
                gate::clock_in_stop(gate, clock, cx);
            }
            let gates = &cx.shared::<Shared>().gates;
            if gates.is_on(gate) && gates.kernel(gate) != Some(kernel) {
                gate::select(gate, kernel, cx);
            }
        }
    }

    /// The peripherals that work in Stop mode, with their clocks and since when
    /// they have asked for them.
    fn working<'a>(
        &'a self,
        ccipr: &'a Ccipr,
        cx: &'a BusCx,
    ) -> impl Iterator<Item = (Gate, Source, Option<Time>)> + 'a {
        let gates = &cx.shared::<Shared>().gates;
        self.clocked.iter().filter_map(|&(gate, selection)| {
            let stop = gates.in_stop(gate);
            let source = selection.source(ccipr)?;
            (gates.is_on(gate) && stop.works).then_some((gate, source, stop.asks))
        })
    }

    /// Refuse a Stop mode in which a peripheral cannot work that is to.
    /// `kept` are the oscillators that RCC keeps on there.
    pub fn stop_check(
        &self,
        ccipr: &Ccipr,
        kept: &[Source],
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let Shared { gates, lpms, srdamr, .. } = cx.shared::<Shared>();
        for (gate, selection) in &self.clocked {
            if !gates.is_on(*gate) || !gates.in_stop(*gate).works {
                continue;
            }
            let last = match autonomous(selection.peripheral) {
                Some(bit) if srdamr & bit == 0 => {
                    return refused(
                        "Stop mode with a peripheral of the SmartRun domain that is to work there \
                         and its AMEN bit in RCC_SRDAMR clear",
                    );
                }
                Some(_) => STOP_2,
                None => STOP_2 - 1,
            };
            if *lpms > last {
                return refused(
                    "a Stop mode in which a peripheral has no function that is to work there: Stop \
                     3, and Stop 2 but for LPUART1, SPI3, I2C3 and ADF1",
                );
            }
            let source = selection.source(ccipr).expect("RCC refuses a reserved selection");
            if matches!(source, Source::Pclk | Source::Sysclk) {
                return refused(
                    "Stop mode with a peripheral that is to work there on PCLK or SYSCLK \
                     (RCC_CCIPR), which stop",
                );
            }
            // TODO: measure on hardware whether a U(S)ART asks for its clock
            // until it knows whether an idle frame follows.
            let is_steady = source == Source::Lse || kept.contains(&source);
            if gates.in_stop(*gate).counts && !is_steady {
                return refused(
                    "Stop mode with IDLEIE of a U(S)ART set and its kernel clock on only while it \
                     asks for it",
                );
            }
        }
        Ok(())
    }

    /// Since when `source` has to run in Stop mode for a peripheral that asks
    /// for its clock, if one does.
    pub fn asked(&self, source: Source, ccipr: &Ccipr, cx: &BusCx) -> Option<Time> {
        let on = self.working(ccipr, cx).filter(|working| working.1 == source);
        let shared = cx.shared::<Shared>();
        let adc = shared.gates.in_stop(self.adcs[0]);
        let for_adc = adc.asks.filter(|_| adc.works && ADC_DAC.source(ccipr) == Some(source));
        on.filter_map(|(.., asks)| asks).chain(for_adc).min()
    }

    /// Whether a peripheral is to work in Stop mode on `source`.
    pub fn is_for_stop(&self, source: Source, ccipr: &Ccipr, cx: &BusCx) -> bool {
        self.working(ccipr, cx).any(|working| working.1 == source)
    }

    /// Clock the peripherals that work in Stop mode: those that ask for it, and
    /// those on the LSE or on one of `kept`, the oscillators that RCC keeps on.
    ///
    /// Section 11.4.24: "the kernel clock is propagated only to the peripheral
    /// requesting it", but one that is kept on "to the kernel clock of the
    /// enabled autonomous peripherals with this oscillator selected".
    pub fn stop_follow(&self, ccipr: &Ccipr, clocks: &Ready, kept: &[Source], cx: &mut BusCx) {
        let working: Vec<_> = self.working(ccipr, cx).collect();
        // Those that a DMA switched off.
        for &(gate, _) in &self.clocked {
            if !working.iter().any(|working| working.0 == gate) {
                gate::clock_in_stop(gate, None, cx);
            }
        }
        for (gate, source, asks) in working {
            let clock = if source == Source::Lse {
                cx.shared::<Shared>().gates.kernel(gate)
            } else if asks.is_some() || kept.contains(&source) {
                clocks.kernel(source)
            } else {
                None
            };
            gate::clock_in_stop(gate, clock, cx);
        }
    }

    /// Whether a peripheral asks for the HSI16 or MSIK outside Stop mode and
    /// that is off. One that starts has the peripheral wait.
    pub fn lacks(&self, ccipr: &Ccipr, clocks: &Ready, cx: &BusCx) -> bool {
        self.working(ccipr, cx).filter(|(.., asks)| asks.is_some()).any(|(_, source, _)| {
            let clock = match source {
                Source::Hsi16 => clocks.hsi16,
                Source::Msik => clocks.msik,
                _ => return false,
            };
            clock.is_some_and(|clock| clock.started().is_none())
        })
    }

    /// Have the oscillators stop, as the gates close in a reset.
    pub fn reset(cx: &mut BusCx) {
        for (domain, _) in cx.shared::<Shared>().gates.oscillators() {
            cx.oscillator_stop(domain);
        }
    }
}

#[cfg(test)]
pub mod tests;
