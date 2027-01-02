//! The Stop modes of the STM32U5: RM0456 rev 7 sections 10.7.4 to 10.7.9 and
//! 11.6, with the wake-up times of DS14216 rev 5 tables 74 and 75.
//!
//! Deep sleep with PWR_CR1's LPMS at 0 to 3 is Stop 0 to Stop 3. HCLK
//! and the PCLKs stop, and with them the core, SysTick and the peripherals of
//! [`stops`], which hold where they were. The LSI and the LSE run on, and so do
//! the IWDG, the RTC and the LPTIMs on them. The pins and the SRAMs stay as
//! they are, but in Stop 3. RCC stops the other oscillators: see
//! [`crate::rcc::u5`]. PWR_SR's STOPF is set, and the booster is off.
//!
//! From Stop 0 to Stop 2, an interrupt from a line of EXTI, which the IWDG's
//! early interrupt has too, from the RTC, an LPTIM, or a U(S)ART, an SPI or an
//! I2C that works there wakes the chip, and so does an event of a line if WFE
//! entered the mode. HCLK runs again, and the core with it, the wake-up time
//! after that. The datasheet has the time for MSIS at 24 MHz and at 1 MHz, and
//! for the HSI16. The model takes a part of it for cycles of MSIS, which a line
//! through both gives, and so has the time for its other ranges.
//!
//! From Stop 2 and Stop 3, the chip wakes in voltage range 4 (sections 10.7.8
//! and 10.7.9), whatever range it was in.
//!
//! In Stop 0 to Stop 2, a DMA asks for the bus clocks when a request or a
//! trigger gives a channel something to do (sections 10.7.2 and 11.4.24). RCC
//! starts the clock that the chip wakes on, and then HCLK runs for its domain
//! until no channel asks: the CPU domain for the GPDMA, with its timers, and
//! the SmartRun domain for the LPDMA, for which PWR_CR2's SRDRUN keeps it on.
//! The core sleeps on, unless there is an interrupt.
// TODO: measure on hardware: the time from a DMA's request in Stop mode to its
// transfer. The model takes the oscillator's start-up time alone, while the
// regulator and the SRAMs may add to it in Stop 1 and Stop 2. Nor does a
// document have the wake-up time from an interrupt while SYSCLK runs already.
//!
//! In Stop 3, the pins are in analog mode, with the pulls of PWR while APC is
//! set, so EXTI sees none of them. Only the interrupt PWR_S3WU wakes the chip,
//! by a flag of PWR_WUSR. The pages of SRAM2 lose what they hold unless RRSB1
//! or RRSB2 keeps them.
//!
//! PWR_CR2's SRAMxPDSy switch off the supply of SRAM1 to SRAM3 by the page and
//! of SRAM4 in Stop mode, and they lose what they hold. The datasheet has a
//! shorter time from Stop 0 and Stop 1 with FLASHFWU and SRAM4FWU set, and from
//! Stop 2 with SRAM4FWU, for MSIS at 24 MHz. The model takes the difference off
//! at every clock. With only one of the two set, Stop 0 and Stop 1 have the
//! time of neither. PRAMPDS has the FMAC lose its memory, PKARAMPDS the PKA,
//! DMA2DRAMPDS the DMA2D its CLUTs, and GPRAMPDS the GFXMMU its look-up table
//! and the LTDC its CLUTs, which Stop 2 and Stop 3 lose at any rate.
//!
//! The datasheet has a longer time from Stop 3 with FSTEN clear, for MSIS at 24
//! MHz. The model adds the difference at every clock.
// TODO: measure on hardware: when the pins leave analog mode (the model: as HCLK
// runs again), whether EXTI sees an edge then (the model: none), and what an
// interrupt that is not PWR_S3WU's does, such as the RTC's own beside WKUP7,
// whose request ES0587 rev 6 section 2.2.2 has beside it.
// TODO: measure on hardware: the wake-up times at other ranges of MSIS, with an
// AHB prescaler, with only one of FLASHFWU and SRAM4FWU, from the SRAMs, for which tables 74 and 75
// have others, and from Stop 0 to Stop 2 with FSTEN clear, for which they have none (the model:
// the same time).
//!
//! On revision Z, a reset by NRST or the IWDG in Stop 2 with a RAM switched
//! off, on the LDO, may lock the chip (ES0587 rev 6 section 2.2.12). It is a
//! finding.
//!
//! Not modelled, and a fault:
//!
//! - Stop 0 and Stop 1 in voltage range 1 to 3. Section 10.7.6 has the
//!   regulator remain "in the same range as in Run mode", and section 10.5.2
//!   has the chip leave Stop mode in range 4.
// TODO: measure on hardware: the range after Stop 0 and Stop 1.
//! - Stop 3 mode entered with a flag of PWR_WUSR set, which the chip leaves at
//!   once (table 105)
//! - a peripheral at work that Stop 0 to 2 may clock on its request (section
//!   10.7.2), and that has to be off in Stop 3 (section 10.7.9): a U(S)ART
//!   without UESM, an I2C without WUPEN, and an LPTIM on another clock than the
//!   LSI and the LSE
//! - a mode entered while a DMA asks for its clock, which delays it (section
//!   10.7.4)
//! - a mode entered while the voltage or the regulator changes

use microsim_core::PeripheralFault;
use microsim_core::chip::DomainId;
use microsim_core::finding::Finding;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use super::{
    DC1RAMPDS, DMA2DRAMPDS, FLASHFWU, GPRAMPDS, LPMS, PKARAMPDS, PRAMPDS, Pwr, SRAM4FWU, SRDRUN,
    refused,
};
use crate::gate::{self, Gate, InStop};
use crate::ramcfg::ecc;
use crate::{Context, Description, Shared, ramcfg};

/// LPMS of Stop 2 and Stop 3.
pub const STOP_2: u32 = 0b010;
pub(super) const STOP_3: u32 = 0b011;

/// The voltage range after a reset, and after Stop 2 and Stop 3.
const RANGE_4: usize = 4;

/// Whether a peripheral of `kind` runs on HCLK or a PCLK, so that Stop mode
/// freezes it: those of [`crate::pwr::stops`] but the LPTIMs. An LPTIM runs on
/// in Stop mode on the LSI or the LSE. The DMAs wait for their [`BusClock`].
pub fn stops(kind: &str) -> bool {
    kind != "lptim" && crate::pwr::stops(kind)
}

/// The signal that is low while the DMA `name` has no HCLK in Stop mode.
pub fn hclk_of(name: &str) -> String {
    format!("{name}_HCLK")
}

/// The clocks of the domain of a DMA in Stop mode, which it asks for: the CPU
/// domain's for the GPDMA, and the SmartRun domain's for the LPDMA.
pub struct BusClock {
    gate: Gate,
    /// The driver of [`hclk_of`].
    hclk: DriverId,
    /// Whether it is the CPU domain, which has the peripherals of [`stops`].
    is_cpu: bool,
    on: bool,
}

impl BusClock {
    pub fn all(chip: &Description, cx: &mut Context) -> Vec<BusClock> {
        let users = ["gpdma", "lpdma", "dac"];
        let dmas = chip.peripherals.iter().filter(|it| users.contains(&&*it.kind));
        let clocks = dmas.map(|dma| {
            let net = cx.signal(&hclk_of(&dma.name));
            BusClock {
                gate: cx.gate(&dma.name),
                hclk: cx.sim.driver_add(net, Electrical::PLACEHOLDER),
                is_cpu: dma.kind == "gpdma",
                on: true,
            }
        });
        clocks.collect()
    }

    /// Switch the clocks of the domain on or off, from the chip's next edge.
    pub fn switch(&mut self, on: bool, cx: &mut BusCx) {
        if self.on != on {
            self.on = on;
            cx.drive(self.hclk, if on { Drive::High } else { Drive::Low });
        }
    }
}

/// Whether a peripheral of `kind` may ask for its clocks in Stop mode. RM0456
/// rev 7 table 116. An LPTIM refuses the mode itself.
fn is_autonomous(kind: &str) -> bool {
    matches!(kind, "usart" | "lpuart" | "spi" | "i2c" | "gpdma" | "lpdma" | "adf" | "mdf")
}

/// The gates of the chip's peripherals that may ask for their clocks in Stop
/// mode.
pub fn autonomous(chip: &Description, cx: &Context) -> Vec<Gate> {
    let peripherals = chip.peripherals.iter().filter(|it| is_autonomous(&it.kind));
    peripherals.map(|peripheral| cx.gate(&peripheral.name)).collect()
}

/// How long the chip takes to wake from a Stop mode, by the clock it wakes on.
#[derive(Clone, Copy, Debug)]
pub struct WakeUpTimes {
    /// On MSIS at 24 MHz and at 1 MHz.
    msis: [Time; 2],
    hsi16: Time,
    /// What FSTEN clear adds, in picoseconds. It is negative if the two times
    /// of the chip are so.
    slower: i128,
    /// What FLASHFWU and SRAM4FWU take off, in picoseconds.
    faster: i128,
}

impl WakeUpTimes {
    /// Those of Stop 0 to Stop 3, on the LDO and on the SMPS.
    pub fn new(cx: &Context) -> [[WakeUpTimes; 4]; 2] {
        ["LDO", "SMPS"].map(|regulator| {
            [0, 1, 2, 3].map(|mode| {
                let time = |clock| cx.time(&format!("twu({regulator},Stop{mode},{clock})"));
                let ps = |clock| i128::from(time(clock).as_ps());
                let slower = if mode == 3 { ps("MSI24,FSTEN0") - ps("MSI24") } else { 0 };
                let faster = if mode == 3 { 0 } else { ps("MSI24") - ps("MSI24,FWU1") };
                let msis = [time("MSI24"), time("MSI1")];
                WakeUpTimes { msis, hsi16: time("HSI16"), slower, faster }
            })
        })
    }

    /// The time on MSIS at `msis_hz`, or on the HSI16 without it, with or
    /// without FSTEN, and with `fwu` the flash and SRAM4 in normal
    /// mode.
    ///
    /// With `a` a time and `n` a number of cycles, `a + n / 24 MHz` and `a + n
    /// / 1 MHz` are the datasheet's times.
    fn on(self, msis_hz: Option<u64>, fsten: bool, fwu: bool) -> Time {
        let [fast, slow] = self.msis.map(|time| i128::from(time.as_ps()));
        let time = match msis_hz.map(i128::from) {
            Some(hz) => fast + (slow - fast) * (24_000_000 - hz) / (23 * hz),
            None => i128::from(self.hsi16.as_ps()),
        };
        let time = time + if fsten { 0 } else { self.slower };
        let time = time - if fwu { self.faster } else { 0 };
        Time::from_ps(u64::try_from(time).expect("a slower clock takes longer"))
    }
}

impl Pwr {
    /// Go into the Stop mode that LPMS selects, at `cx.cycle`.
    pub(super) fn stop_enter(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mode = self.cr1 & LPMS;
        if mode == STOP_3 {
            self.wake_up.read(cx);
            if self.wake_up.status(cx) != 0 {
                return refused(
                    "Stop 3 mode with a flag of PWR_WUSR set, which the chip leaves at once",
                );
            }
        }
        if self.is_changing(cx)? {
            return refused("Stop mode while the voltage or the regulator still changes");
        }
        if mode < STOP_2 && cx.shared::<Shared>().clocks.range() != RANGE_4 {
            return refused(
                "Stop 0 or Stop 1 mode in voltage range 1 to 3, as RM0456 rev 7 sections 10.5.2 \
                 and 10.7.6 disagree on the range after it",
            );
        }
        if self.is_autonomous_at_work(cx) {
            return refused(
                "Stop mode with a U(S)ART, an SPI, an I2C or a DMA at work, which may ask for its \
                 clock there",
            );
        }
        cx.shared_mut::<Shared>().u5.booster.stop();
        self.usb_pads_follow(true, cx);
        self.stopf = true;
        if mode == STOP_3 {
            cx.drive(self.pins_off, Drive::High);
        }
        for sram in &self.srams {
            // Section 10.10.2: RRSB1 and RRSB2 have the pages of SRAM2 in Stop
            // 3.
            let is_off = if mode == STOP_3 && sram.standby_on != 0 {
                self.cr1 & sram.standby_on == 0
            } else {
                self.powers_off() & sram.stop_off != 0
            };
            if is_off {
                ecc::power_off(sram.base, cx);
            }
        }
        if self.cr2 & PRAMPDS != 0 {
            cx.shared_mut::<Shared>().u5.pram_losses += 1;
        }
        if self.cr2 & PKARAMPDS != 0 {
            cx.shared_mut::<Shared>().u5.pka_ram_losses += 1;
        }
        if self.cr2 & DMA2DRAMPDS != 0 {
            cx.shared_mut::<Shared>().u5.dma2d_ram_losses += 1;
        }
        let has_graphics_off = self.cr2 & GPRAMPDS != 0;
        if has_graphics_off {
            cx.shared_mut::<Shared>().u5.gfxmmu_ram_losses += 1;
        }
        if has_graphics_off || matches!(mode, STOP_2 | STOP_3) {
            cx.shared_mut::<Shared>().u5.ltdc_ram_losses += 1;
        }
        cx.gate(Pwr::stopped(cx), false);
        self.bus_clocks.iter_mut().for_each(|clock| clock.switch(false, cx));
        self.is_stopped = true;
        let asks_bus = (self.cr2 & SRDRUN != 0 && mode != STOP_3).then_some(cx.time());
        let in_stop = InStop { asks_bus, ..InStop::default() };
        cx.shared_mut::<Shared>().gates.in_stop_set(self.gate, in_stop);
        gate::oscillators_stop(true, cx);
        Ok(())
    }

    /// Wake from Stop mode at `cx.cycle`, on the clock that RCC selected on the
    /// way in.
    pub(super) fn stop_wake(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mode = self.cr1 & LPMS;
        if mode == STOP_3 {
            self.monitors.stop_3_check(self.svmcr, cx)?;
        }
        if mode >= STOP_2 {
            cx.shared_mut::<Shared>().clocks.range_set(RANGE_4)?;
            self.vos = 0;
            ramcfg::check(cx);
        }
        let shared = cx.shared::<Shared>();
        let msis_hz = (!shared.u5.wakes_on_hsi16).then_some(shared.u5.booster.sysclk_hz);
        // The flash's bit is for Stop 0 and Stop 1 only (section 10.10.2).
        let bits = if mode < STOP_2 { FLASHFWU | SRAM4FWU } else { SRAM4FWU };
        let fwu = self.cr2 & bits == bits;
        let times = self.wake_up_times[usize::from(self.smps)][mode as usize];
        let time = times.on(msis_hz, self.fsten, fwu);
        let ps = u128::from(time.as_ps()) * u128::from(shared.clocks.rate().hz);
        let cycles = ps.div_ceil(1_000_000_000_000) as u64;
        cx.core_halt(cycles);
        // A domain runs from the edge after the one that opens it.
        self.starts = Some(cx.cycle + cycles - 1);
        self.is_stopped = false;
        Ok(())
    }

    /// Report a reset out of Stop 2 mode on the LDO with a RAM switched off,
    /// which may lock the chip until its supply is taken away.
    ///
    /// ES0587 rev 6 section 2.2.12, on revision Z only, ES0499 rev 12 section
    /// 2.2.22, on revision W only, and ES0553 rev 6 section 2.2.10, on
    /// revision X only (table 3 of each).
    pub(super) fn stop_2_reset_check(&self, cx: &mut BusCx) {
        let rams = self.srams_off | PRAMPDS | DC1RAMPDS | PKARAMPDS | DMA2DRAMPDS | GPRAMPDS;
        let has_ram_off = self.cr2 & rams != 0 || self.cr4 != 0;
        if self.may_lock_up && self.cr1 & LPMS == STOP_2 && !self.smps && has_ram_off {
            let by = "a reset in Stop 2 mode with a RAM off (ES0587 rev 6 section 2.2.12, \
                      ES0499 rev 12 section 2.2.22, ES0553 rev 6 section 2.2.10)";
            cx.report(Finding::erratum(cx.clock.time_of_edge(cx.cycle), by));
        }
    }

    /// Start HCLK again once the chip has woken, or have the chip poll PWR when
    /// it will have.
    pub(super) fn stop_follow(&mut self, cx: &mut BusCx) {
        let Some(cycle) = self.starts else { return };
        if cx.cycle >= cycle {
            self.starts = None;
            cx.drive(self.pins_off, Drive::Low);
            self.usb_pads_follow(false, cx);
            cx.gate(Pwr::stopped(cx), true);
            self.bus_clocks.iter_mut().for_each(|clock| clock.switch(true, cx));
            gate::oscillators_stop(false, cx);
        } else if let Some(waker) = &self.waker {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
    }

    /// In Stop mode, switch the clocks of a domain on once SYSCLK runs for its
    /// DMA, which asks for them, and off as that no longer does. SRDRUN asks
    /// for the SmartRun domain's all the time (section 11.4.24).
    ///
    /// Section 10.7.2: the system clock is "distributed to all peripherals
    /// enabled in the RCC". While the chip wakes, those that are on stay on.
    pub(super) fn bus_clocks_follow(&mut self, cx: &mut BusCx) {
        if !self.is_stopped {
            return;
        }
        let ready_at = cx.shared::<Shared>().u5.sysclk_in_stop;
        for index in 0..self.bus_clocks.len() {
            let clock = &mut self.bus_clocks[index];
            let gates = &cx.shared::<Shared>().gates;
            let is_kept = !clock.is_cpu && gates.in_stop(self.gate).asks_bus.is_some();
            let asks = is_kept || gates.in_stop(clock.gate).asks_bus.is_some();
            let edge = ready_at.filter(|_| asks).map(|at| cx.clock.edge_at_or_after(at));
            let is_on = edge.is_some_and(|edge| cx.cycle >= edge);
            if is_on != clock.on {
                clock.switch(is_on, cx);
                if clock.is_cpu {
                    cx.gate(Pwr::stopped(cx), is_on);
                }
            }
            if let (false, Some(edge), Some(waker)) = (is_on, edge, &self.waker) {
                cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(edge)));
                cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(edge), waker.clone()));
            }
        }
    }

    /// Whether LPMS selects Stop 3 mode.
    fn selects_stop_3(&self) -> bool {
        self.cr1 & LPMS == STOP_3
    }

    /// Request PWR_S3WU while LPMS selects Stop 3 mode and PWR_WUSR has a flag.
    pub(super) fn requests_update(&mut self, cx: &BusCx) {
        self.requests = self.selects_stop_3() && self.wake_up.status(cx) != 0;
    }

    /// Tell the RTC and TAMP of Stop 3 mode, and whether their interrupts are
    /// among the events that end it.
    pub(super) fn stop_3_publish(&self, cx: &mut BusCx) {
        let with = self.selects_stop_3().then(|| self.wake_up.internal());
        cx.shared_mut::<Shared>().stop_3_with = with;
    }

    /// The domain of what Stop mode stops.
    fn stopped(cx: &BusCx) -> DomainId {
        cx.shared::<Shared>().stopped.expect("a chip with a PWR has the domain")
    }
}

#[cfg(test)]
mod tests;
