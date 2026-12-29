//! The clock outputs MCO and LSCO of the STM32U5: RM0456 rev 7 sections
//! 11.4.22, 11.8.6 and 11.8.49.
//!
//! RCC_CFGR1's MCOSEL selects a clock and MCOPRE divides it: see
//! [`crate::mco`]. SYSCLK has the edges of the chip's clock, or of the clock on
//! OSC_IN if it is the bypassed HSE. The other clocks have edges from when they
//! are ready. RCC_BDCR's LSCOEN puts the LSI or the LSE, by LSCOSEL, on PA2,
//! whatever the port's setup, as "These functions have priority over the
//! configuration in the standard GPIO registers" (section 13.3.2). The LSE
//! reaches both outputs once LSESYSRDY is set (section 11.4.7).
//!
//! The manual does not say what an output carries while its clock is off. An
//! output of such a clock is a fault, as is switching the clock off.
//!
//! In Stop mode, MCO goes on with the LSI or the LSE. "In Stop modes, selection
//! of available clock signals may be limited", so with another clock Stop mode
//! is refused. LSCO goes on in every mode, and over every reset but a power-on
//! reset.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::{Rate, Time};

use super::backup::{LSCOEN, LSCOSEL};
use super::{HSE, PLL1, Rcc, Tree, pll, refused};
use crate::mco::{Carried, Output, Source, Traits};
use crate::oscillator::Oscillator;
use crate::{LscoPin, Shared};

/// MCOSEL's values.
pub const SYSCLK: u32 = 0b0001;
pub const MSIS: u32 = 0b0010;
pub const HSI16: u32 = 0b0011;
pub const HSE_OUT: u32 = 0b0100;
pub const PLL1_R: u32 = 0b0101;
pub const LSI: u32 = 0b0110;
pub const LSE: u32 = 0b0111;
pub const HSI48: u32 = 0b1000;
pub const MSIK: u32 = 0b1001;

/// RCC's waits for the end of a high half of MCO and of LSCO.
pub const MCO_WAIT: u64 = 3;
const LSCO_WAIT: u64 = 4;

/// The clock of `oscillator`, while it runs.
fn clock(oscillator: Option<&Oscillator>) -> Option<Source> {
    let oscillator = oscillator?;
    Some(Source::from_ready((Rate::from(oscillator.hz()), 1), oscillator.ready_at()?))
}

impl Rcc {
    /// RCC_CFGR1's MCOSEL.
    pub(super) fn mcosel(&self) -> u32 {
        self.mco >> 24 & 0xF
    }

    /// The clock that MCO carries, if one.
    fn mco_source(&self, cx: &BusCx) -> Result<Option<Source>, PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let divider = match self.mco >> 28 {
            pre @ 0..=4 => 1 << pre,
            _ => return refused("a reserved value of RCC_CFGR1's MCOPRE"),
        };
        let source = match self.mcosel() {
            0 => return Ok(None),
            SYSCLK => {
                let rate = (self.sysclk(self.tree, 1), 1);
                // A switch between clocks of one rate keeps SYSCLK's edges, so
                // there are no changes to count.
                Some(match self.hse.edges().filter(|_| self.tree.sws == HSE) {
                    Some(edge) => Source::from_ready(rate, edge),
                    None => Source::sysclk(rate, 0),
                })
            }
            MSIS => clock(Some(&self.msis)),
            HSI16 => clock(Some(&self.hsi16)),
            HSE_OUT => clock(self.hse.oscillator()),
            PLL1_R => {
                let rate = (self.sysclk(Tree { sws: PLL1, ..self.tree }, 1), 1);
                let on = self.tree.plls[0].cfgr & pll::REN != 0;
                let ready = self.plls[0].ready_at().filter(|_| on);
                ready.map(|ready| Source::from_ready(rate, ready))
            }
            LSI => clock(Some(&cx.shared::<Shared>().lsi)),
            LSE => clock(self.backup.lse_sys(now)),
            HSI48 => clock(Some(&self.hsi48)),
            MSIK => clock(Some(&self.msik)),
            _ => return refused("a reserved value of RCC_CFGR1's MCOSEL"),
        };
        match source {
            Some(source) => Ok(Some(source.divided_by(divider))),
            None => refused("the clock output MCO (RCC_CFGR1 MCOSEL) of a clock that is off"),
        }
    }

    /// Take MCOSEL and MCOPRE of a new RCC_CFGR1.
    pub(super) fn mco_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let old = std::mem::replace(&mut self.mco, value);
        self.mco_source(cx).map(|_| ()).inspect_err(|_| self.mco = old)
    }

    /// Have MCO and LSCO carry what the registers ask for, as RCC is polled.
    pub(super) fn outputs_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let source = self.mco_source(cx)?;
        self.mco_output.follow(source, self.waker.as_ref(), cx);
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        let Some(LscoPin { pin, driver, .. }) = &shared.lsco else { return Ok(()) };
        let what = match self.backup.lsco_clock(now, shared) {
            _ if self.backup.lsco() & LSCOEN == 0 => Carried::Released,
            Some(source) => Carried::Clock(source),
            None => Carried::NoClock,
        };
        let output = || Output::on_net(pin.net, *driver, LSCO_WAIT, Traits::UNMEASURED);
        self.lsco_output.get_or_insert_with(output).carry(what, self.waker.as_ref(), cx);
        Ok(())
    }

    /// Refuse Stop mode with MCO of a clock that it stops.
    pub(super) fn mco_stop_check(&self) -> Result<(), PeripheralFault> {
        match self.mcosel() {
            0 | LSI | LSE => Ok(()),
            _ => refused(
                "Stop mode with the clock output MCO (RCC_CFGR1 MCOSEL) of a clock that stops",
            ),
        }
    }
}

impl super::Backup {
    /// LSCOEN and LSCOSEL.
    pub(super) fn lsco(&self) -> u32 {
        self.bdcr & (LSCOEN | LSCOSEL)
    }

    /// The clock that LSCOSEL selects, while it runs.
    fn lsco_clock(&self, now: Time, shared: &Shared) -> Option<Source> {
        match self.bdcr & LSCOSEL {
            0 => clock(Some(&shared.lsi)),
            _ => clock(self.lse_sys(now)),
        }
    }
}

#[cfg(test)]
pub mod tests;
