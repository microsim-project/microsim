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
//! The manual does not say what an output carries while its clock is off. MCO
//! is at a level that nobody knows until the clock is ready. LSCO of a clock
//! that is off is a fault, as is switching off the clock of either.
//!
//! The clocks that the timers and the LPTIMs capture are on nets of their own
//! while they run (section 11.4.23), and TIMICSEL in RCC_CCIPR1 has the
//! dividers of the HSI16 and the MSI run. So are the clocks of the RNG and
//! of the USB, and of the PHY of the OTG_HS, while those are clocked in RCC.
//! They may be off, which the RNG and the USB check themselves. The HSI48 is on
//! one for the CRS.
//!
//! In Stop mode, MCO goes on with the LSI or the LSE. "In Stop modes, selection
//! of available clock signals may be limited", so with another clock Stop mode
//! is refused. LSCO goes on in every mode, and over every reset but a power-on
//! reset.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::Drive;
use microsim_core::sim::{Rate, Time};

use super::backup::{LSCOEN, LSCOSEL};
use super::pll::Pll;
use super::{FROM_HSE, HSE, PLL1, Rcc, Tree, pll, refused};
use crate::mco::{self, Carried, Output, Source, Traits};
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

/// TIMICSEL in RCC_CCIPR1 (section 11.8.47): bit 2 starts the dividers, bit 1
/// has the MSIK in place of the MSIS over 1024, and bit 0 over 4.
pub const TIMICSEL: u32 = 0b111 << 29;

/// SAESSEL in RCC_CCIPR2 (section 11.8.47): the SHSI, or the SHSI over 2.
pub(super) const SAESSEL: u32 = 1 << 11;
/// RNGSEL in RCC_CCIPR2 (section 11.8.47): the HSI48, the HSI48 over 2, or the
/// HSI16.
pub const RNGSEL: u32 = 0b11 << 12;

/// ICLKSEL in RCC_CCIPR1 (section 11.8.46), the clock of the USB: the HSI48,
/// the output Q of PLL2 or of PLL1, or MSIK.
pub const ICLKSEL: u32 = 0b11 << 26;

/// OTGHSSEL in RCC_CCIPR2 (section 11.8.47), the clock of the OTG_HS's PHY: the
/// HSE, the output P of PLL1, or either over 2.
pub const OTGHSSEL: u32 = 0b11 << 30;

/// The signals of the clocks that RCC gives the timers, the LPTIMs, the RNG,
/// the CRS, the USB, and the PHY of the OTG_HS.
pub const PERIPHERAL_CLOCKS: [&str; 14] = [
    mco::LSI,
    mco::LSE,
    mco::HSE_32,
    mco::MSIS,
    mco::MSIK,
    mco::HSI16,
    mco::MSI_1024,
    mco::MSI_4,
    mco::HSI_256,
    mco::RNG,
    mco::HSI48,
    mco::USB,
    mco::SAES,
    mco::OTG_HS_PHY,
];

/// What these do as they change, which nothing outside the chip sees.
pub const PERIPHERAL_CLOCK: Traits = Traits { idle: Drive::Unknown, at_once: true };

/// Refuse a change of TIMICSEL that moves a divider while it runs, from `old`
/// to `new`, values of RCC_CCIPR1.
///
/// "The clock division must be disabled
/// (TIMICSEL configured to 0xx) before selecting or changing a clock sources
/// division."
pub fn timicsel_check(old: u32, new: u32) -> Result<(), PeripheralFault> {
    let runs = |value: u32| value & 0b100 << 29 != 0;
    if runs(old) && runs(new) && (old ^ new) & TIMICSEL != 0 {
        return refused(
            "a change of RCC_CCIPR1's TIMICSEL without 0xx in between, which stops the dividers",
        );
    }
    Ok(())
}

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

    /// The clock that MCO carries, if it has one that runs.
    fn mco_source(&self, cx: &BusCx) -> Result<Option<Source>, PeripheralFault> {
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
            LSE => self.backup.lse_sys_clock(),
            HSI48 => clock(Some(&self.hsi48)),
            MSIK => clock(Some(&self.msik)),
            _ => return refused("a reserved value of RCC_CFGR1's MCOSEL"),
        };
        Ok(source.map(|source| source.divided_by(divider)))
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

    /// Have the nets of [`PERIPHERAL_CLOCKS`] carry the clocks that run. The
    /// LSE is there from when LSESYSRDY is set.
    // TODO: measure on hardware where the dividers of TIMICSEL start. The model
    // has them divide from the oscillator's first edge.
    pub(super) fn peripheral_clocks_follow(&mut self, cx: &mut BusCx) {
        let timicsel = self.ccipr[0] >> 29;
        let msi = |bit: u32| if timicsel & bit != 0 { &self.msik } else { &self.msis };
        let divided = |oscillator, divider| {
            let clock = clock(Some(oscillator)).filter(|_| timicsel & 0b100 != 0)?;
            Some(clock.divided_by(divider))
        };
        let rng = match (self.ccipr[1] & RNGSEL) >> RNGSEL.trailing_zeros() {
            0b00 => clock(Some(&self.hsi48)),
            0b01 => clock(Some(&self.hsi48)).map(|hsi48| hsi48.divided_by(2)),
            _ => clock(Some(&self.hsi16)),
        };
        let usb = match (self.ccipr[0] & ICLKSEL) >> ICLKSEL.trailing_zeros() {
            0b00 => clock(Some(&self.hsi48)),
            0b01 => self.pll_clock_source(1, pll::QEN, Pll::q),
            0b10 => self.pll_clock_source(0, pll::QEN, Pll::q),
            _ => clock(Some(&self.msik)),
        };
        let phy = self.ccipr[1] >> OTGHSSEL.trailing_zeros();
        let phy_source = match phy & 1 {
            0 => clock(self.hse.oscillator()),
            // "If selecting this option, then only HSE input should be selected
            // in PLL1SRC."
            _ if self.tree.plls[0].cfgr & pll::SRC == FROM_HSE => {
                self.pll_clock_source(0, pll::PEN, Pll::p)
            }
            _ => None,
        };
        let phy_source = phy_source.map(|source| source.divided_by(u64::from(1 + (phy >> 1 & 1))));
        let saes = clock(self.shsi.as_ref());
        let saes =
            saes.map(|shsi| shsi.divided_by(if self.ccipr[1] & SAESSEL == 0 { 1 } else { 2 }));
        let is_clocked = |gate| cx.shared::<Shared>().gates.is_on(gate);
        let sources = [
            clock(Some(&cx.shared::<Shared>().lsi)),
            self.backup.lse_sys_clock(),
            clock(self.hse.oscillator()).map(|hse| hse.divided_by(32)),
            clock(Some(&self.msis)),
            clock(Some(&self.msik)),
            clock(Some(&self.hsi16)),
            divided(msi(0b010), 1024),
            divided(msi(0b001), 4),
            divided(&self.hsi16, 256),
            rng.filter(|_| is_clocked(self.rng_gate)),
            clock(Some(&self.hsi48)),
            usb.filter(|_| is_clocked(self.usb_gate)),
            saes.filter(|_| is_clocked(self.saes_gate)),
            phy_source.filter(|_| self.has_phy_clock),
        ];
        for (output, source) in self.peripheral_clocks.iter_mut().zip(sources) {
            output.follow(source, None, cx);
        }
    }

    /// An output of the PLL with the index `index`, while `enable` has it on.
    /// `divides` is what it divides the source by.
    fn pll_clock_source(
        &self,
        index: usize,
        enable: u32,
        divides: fn(Pll) -> u64,
    ) -> Option<Source> {
        let pll = self.tree.plls[index];
        let ready = self.plls[index].ready_at().filter(|_| pll.cfgr & enable != 0)?;
        let (rate, divider) = self.pll_source(self.tree, pll)?;
        let divider = divider * divides(pll);
        let nominal_hz = (rate.nominal_hz * pll.factor() + divider / 2) / divider;
        Some(Source::from_ready((rate.derived(nominal_hz), 1), ready))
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

    /// The LSE as the peripherals get it, from its first edge once LSESYSRDY is
    /// set.
    fn lse_sys_clock(&self) -> Option<Source> {
        let ready = self.lse_sys_ready_at()?;
        let lse = self.lse.as_ref()?;
        let first = lse.edge(lse.edge_at_or_after(ready)?)?;
        Some(Source::from_ready((Rate::from(lse.hz()), 1), first))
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
