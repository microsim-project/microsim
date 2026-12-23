//! The clock output LSCO, which puts the LSI or the LSE on PA2, as LSCOEN and
//! LSCOSEL in RCC_CSR1, RCC_BDCR on the G0, set it up.
//!
//! It goes on in Stop mode, and on the G0 in Standby. Only a power-on reset of
//! the RTC domain clears its bits (RM0490 rev 6 section 6.4.22 and RM0444 rev 6
//! section 5.4.23), so it goes on through other resets, where the LSI stops
//! unless the RTC or the watchdog asks for it. It has no clock then.
//!
//! LSCO has its pin from LSCOEN on. RM0444 section 5.2.15 has it as an
//! additional function, which RM0490 section 8.3.1 sets "regardless of the
//! GPIOx_MODER register setting", with analog mode recommended. RM0490 section
//! 6.2.13 asks for alternate function mode instead. On the C0, the model takes
//! any setup in which the port neither drives nor pulls the pin, and refuses
//! the others, and a change of it while LSCO is on. On the G0 it takes any
//! setup, and the port lets go of the pin: a revision B STM32G071 on a
//! NUCLEO-G071RB has LSCO on PA2, or PA2 low without its clock, with the port
//! in input mode with either pull, in output mode driving high or low, in
//! analog mode and on AF0.
//!
//! On the C0, switching it on with its clock off is a fault, and so is stopping
//! its clock. On the G0 the pin is low then. A revision B STM32G071 on a
//! NUCLEO-G071RB drives PA2 low with LSCOSEL at the LSI and LSION clear, and
//! does not start the LSI. Clearing LSION with LSCO on stops the LSI, and the
//! pin goes low.
//!
//! On the C0, a change of LSCOSEL ends the high half the pin is in, and goes
//! on with the next rising edge of the new clock, as nothing says otherwise.
//! On the G0 it changes at once. A revision B STM32G071 on a NUCLEO-G071RB
//! cuts the half short and has the LSE at its level, but holds the pin low
//! for one to two periods of the LSI before it has the LSI: the model until
//! its second rising edge.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;

use super::{LSCOEN, LSCOSEL, Rcc, SW_LSE, SW_LSI};
use crate::mco::{Carried, Output, Source};
use crate::{LscoPin, Shared};

/// Give LSCO its pin, or give it back to the port, and tell the ports.
pub(super) fn give_lsco_pin(on: bool, cx: &mut BusCx) {
    let shared = cx.shared_mut::<Shared>();
    shared.give_lsco_pin(on);
    if let Some(lsco) = &shared.lsco {
        let taken = lsco.taken;
        cx.pass_on(taken, if on { Drive::High } else { Drive::Low });
    }
}

impl Rcc {
    /// The bits of RCC_CSR1 that set LSCO up, and whether the clock that they
    /// select runs, before a write.
    pub(super) fn lsco_setup(&self, shared: &Shared) -> (u32, bool) {
        (self.csr1 & (LSCOEN | LSCOSEL), self.lsco_clock(shared).is_some())
    }

    /// The clock that LSCOSEL selects, while it runs.
    fn lsco_clock(&self, shared: &Shared) -> Option<Source> {
        let source = if self.csr1 & LSCOSEL != 0 { SW_LSE } else { SW_LSI };
        let ready = self.ready_at(source, shared)?;
        let clock = Source::from_ready(self.sysclk(self.cr, source), ready);
        Some(match self.lsco_to_lsi {
            Some(time) if source == SW_LSI => clock.from_second_rise_after(time),
            _ => clock,
        })
    }

    /// Note a change of LSCOSEL from the LSE to the LSI at `now`, by a write of
    /// RCC_CSR1 that found it at `old`, with LSCO on before and after.
    pub(super) fn note_lsco_select(&mut self, old: u32, now: Time) {
        let lsi = self.csr1 & (LSCOEN | LSCOSEL) == LSCOEN;
        if !lsi {
            self.lsco_to_lsi = None;
        } else if old & (LSCOEN | LSCOSEL) == LSCOEN | LSCOSEL && self.layout.lsco_waits_for_the_lsi
        {
            self.lsco_to_lsi = Some(now);
        }
    }

    /// Refuse what a write has made of LSCO, which was set up as `before`.
    /// After a reset it may be on without a clock, which other writes leave so.
    pub(super) fn check_lsco(
        &self,
        before: (u32, bool),
        shared: &Shared,
    ) -> Result<(), PeripheralFault> {
        let (setup, runs) = self.lsco_setup(shared);
        let unknown = self.layout.lsco_traits.idle == Drive::Unknown;
        let refused = unknown && setup & LSCOEN != 0 && !runs;
        if refused && (before.1 || setup != before.0) {
            return Err(PeripheralFault::Unmodelled {
                what: "the clock output LSCO (LSCOEN) of a clock that is off",
            });
        }
        Ok(())
    }

    /// Give LSCO its pin, or give it back, as a write of RCC_CSR1 switches it
    /// to `on`.
    pub(super) fn switch_lsco(&self, on: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if on {
            let Some(lsco) = &cx.shared::<Shared>().lsco else {
                return Err(PeripheralFault::Unmodelled {
                    what: "the clock output LSCO (LSCOEN) on a part without its pin",
                });
            };
            let pin = &lsco.pin;
            if !lsco.over_port && cx.nets.driving(pin.net).contains(&pin.chip) {
                return Err(PeripheralFault::Unmodelled {
                    what: "the clock output LSCO (LSCOEN) while a GPIO port drives or pulls its pin",
                });
            }
        }
        give_lsco_pin(on, cx);
        Ok(())
    }

    /// Have LSCO carry what RCC_CSR1 asks for, as RCC is polled.
    pub(super) fn follow_lsco(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        let Some(LscoPin { pin, driver, .. }) = &shared.lsco else { return };
        let what = match self.lsco_clock(shared) {
            _ if self.csr1 & LSCOEN == 0 => Carried::Released,
            Some(clock) => Carried::Clock(clock),
            None => Carried::NoClock,
        };
        // RCC's other waits are 0 to 8.
        let traits = self.layout.lsco_traits;
        let output = self.lsco.get_or_insert_with(|| Output::on_net(pin.net, *driver, 9, traits));
        output.carry(what, self.waker.as_ref(), cx);
    }

    /// Refuse a mode, Standby or Shutdown, in which LSCO would not go on as the
    /// documents have it.
    pub(super) fn check_lsco_standby(
        &self,
        mode: Reset,
        shared: &Shared,
    ) -> Result<(), PeripheralFault> {
        // The C0's RTC domain has no supply then, which switches LSCO off.
        if self.csr1 & LSCOEN == 0 || !self.layout.rtc_in_standby {
            return Ok(());
        }
        let what = match mode {
            // RM0444 rev 6 section 5.2.15 has LSCO in Stop 0, Stop 1 and
            // Standby, and DS12232 rev 5 section 3.9 "in all low-power modes".
            Reset::Shutdown => {
                "Shutdown mode with the clock output LSCO on, which the documents disagree on"
            }
            _ if self.csr1 & LSCOSEL == 0 && !shared.lsi.outlasts_reset() => {
                "Standby mode with the clock output LSCO on the LSI, which only LSION keeps on"
            }
            _ => return Ok(()),
        };
        Err(PeripheralFault::Unmodelled { what })
    }
}
