//! The resus circuit, "an automatic resuscitation circuit": RP2040 datasheet
//! section 2.15.5, and RP2350 datasheet section 8.1.5. Sections and tables are
//! the RP2040's.
//!
//! While ENABLE of CLK_SYS_RESUS_CTRL is set, it "counts edges on clk_sys
//! during a timeout interval controlled by clk_ref, and forces clk_sys to be
//! driven from clk_ref if no clk_sys edges are detected". The chip stands still
//! from the write that stops the clock until TIMEOUT cycles of `clk_ref` later,
//! and goes on from there. RESUSSED is then set, and the interrupt
//! CLK_SYS_RESUS with it, until firmware sets CLEAR. From then on `clk_sys`
//! runs as CLK_SYS_CTRL has it again.
//!
//! What stops `clk_sys` is a PLL that it runs from, as that is powered down, or
//! reset, or has no output as `clk_sys` is switched to it.
//!
//! Not modelled, and faults: FRCE without ENABLE or together with CLEAR, the
//! circuit disabled while it drives `clk_sys`, a resuscitation while
//! CLK_SYS_DIV is not 1, and a TIMEOUT that is so short that a running
//! `clk_sys` may count as stopped. A clock on a pin or an oscillator that
//! `clk_sys` runs from is a fault as it stops, with the circuit or without.
// TODO: measure on hardware how long the chip stands still. The circuit may
// look for edges only from the start of one interval to the next.
// TODO: check on hardware whether CLK_SYS_DIV divides clk_ref after a
// resuscitation, and whether FRCE needs ENABLE.

use microsim_core::sim::Time;

use super::{NO_OUTPUT, PS, Source, Tree};

/// The bits of CLK_SYS_RESUS_CTRL (table 238). TIMEOUT "is expressed as a
/// number of clk_ref cycles".
const TIMEOUT: u32 = 0xFF;
const ENABLE: u32 = 1 << 8;
const FRCE: u32 = 1 << 12;
const CLEAR: u32 = 1 << 16;

/// The state of the resus circuit.
#[derive(Clone, Copy)]
pub(super) struct Resus {
    /// CLK_SYS_RESUS_CTRL.
    pub(super) ctrl: u32,
    /// RESUSSED: "Clock has been resuscitated" (table 239). `clk_sys` runs from
    /// `clk_ref`, whatever CLK_SYS_CTRL says.
    pub(super) resussed: bool,
}

impl Resus {
    /// As after reset.
    pub(super) fn new() -> Resus {
        Resus { ctrl: TIMEOUT, resussed: false }
    }

    /// The circuit with `value` written to CLK_SYS_RESUS_CTRL.
    pub(super) fn with_ctrl(self, value: u32) -> Result<Resus, &'static str> {
        let ctrl = value & (CLEAR | FRCE | ENABLE | TIMEOUT);
        if ctrl & FRCE != 0 && ctrl & (CLEAR | ENABLE) != ENABLE {
            return Err("a forced resus without ENABLE or together with CLEAR");
        }
        let resussed = self.resussed && ctrl & CLEAR == 0;
        if resussed && ctrl & ENABLE == 0 {
            return Err("disabling the resus circuit while it drives clk_sys");
        }
        Ok(Resus { ctrl, resussed })
    }

    /// Whether it looks for the edges of `clk_sys`.
    pub(super) fn watches(self) -> bool {
        self.ctrl & ENABLE != 0 && self.ctrl & CLEAR == 0 && !self.resussed
    }
}

impl Tree {
    /// Whether the chip goes on if the PLL that `clk_sys` runs from, without
    /// `clk_ref` between them, stops.
    pub(crate) fn survives_its_pll(&self) -> bool {
        self.resus.watches() && !matches!(self.sys_source(), Ok(Source::Ref))
    }

    /// Have `clk_sys` run from `clk_ref` if the circuit finds it stopped at
    /// `now`, or is forced to. Returns how long it then stood still.
    pub(super) fn resuscitate(&mut self, now: Time) -> Result<Option<Time>, &'static str> {
        if !self.resus.watches() {
            return Ok(None);
        }
        let reference = self.ref_rate(now)?;
        let timeout = u128::from(self.resus.ctrl & TIMEOUT);
        let stopped =
            self.survives_its_pll() && self.sys_rate(now).is_err_and(|why| why == NO_OUTPUT);
        if !stopped && self.resus.ctrl & FRCE == 0 {
            // TIMEOUT "must be >= 2x clk_ref_freq/min_clk_tst_freq" (table
            // 238).
            let sys = self.sys_rate(now)?;
            if timeout * u128::from(sys.hz) * u128::from(reference.divider)
                < 2 * u128::from(reference.hz) * u128::from(sys.divider)
            {
                return Err("a resus TIMEOUT of less than two cycles of clk_sys");
            }
            return Ok(None);
        }
        if self.variant.divisor(self.sys_div, !0) != 1 {
            return Err("a resus while clk_sys has a divisor");
        }
        self.resus.resussed = true;
        let cycles = if stopped { timeout } else { 0 };
        let ps = cycles * u128::from(reference.divider) * PS / u128::from(reference.hz);
        Ok(Some(Time::from_ps(ps as u64)))
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
