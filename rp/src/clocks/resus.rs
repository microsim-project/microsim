//! The resus circuit, "an automatic resuscitation circuit": RP2040 datasheet
//! section 2.15.5, and RP2350 datasheet section 8.1.5. Sections and tables are
//! the RP2040's.
//!
//! While ENABLE of CLK_SYS_RESUS_CTRL is set, it "counts edges on clk_sys
//! during a timeout interval controlled by clk_ref, and forces clk_sys to be
//! driven from clk_ref if no clk_sys edges are detected". The intervals follow
//! each other from when the circuit was enabled, each TIMEOUT and one cycles of
//! `clk_ref` long. The chip stands still from the write that stops the clock to
//! the end of the first whole interval after it, and goes on from there.
//! RESUSSED is then set, and the interrupt CLK_SYS_RESUS with it, until
//! firmware sets CLEAR or disables the circuit. From then on `clk_sys` runs as
//! CLK_SYS_CTRL has it again. Until then it is `clk_ref`, which CLK_SYS_DIV
//! does not divide. FRCE does nothing without ENABLE.
//!
//! The datasheet does not tell of the intervals, the divider, FRCE alone and
//! the circuit disabled. These are as on an RP2040 B1. With a TIMEOUT of 255,
//! that took the same time for stops at ten places over an interval, and 256
//! cycles of `clk_ref` more for the next two.
//!
//! What stops `clk_sys` is a PLL that it runs from, as that is powered down, or
//! reset, or has no output as `clk_sys` is switched to it.
//!
//! Not modelled, and faults: FRCE together with CLEAR, and a TIMEOUT that is so
//! short that a running `clk_sys` may count as stopped. A clock on a pin or an
//! oscillator that `clk_sys` runs from is a fault as it stops, with the circuit
//! or without.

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
    /// When the first of its intervals began.
    since: Time,
}

impl Resus {
    /// As after reset.
    pub(super) fn new() -> Resus {
        Resus { ctrl: TIMEOUT, resussed: false, since: Time::ZERO }
    }

    /// The circuit with `value` written to CLK_SYS_RESUS_CTRL at `now`.
    pub(super) fn with_ctrl(self, value: u32, now: Time) -> Result<Resus, &'static str> {
        let ctrl = value & (CLEAR | FRCE | ENABLE | TIMEOUT);
        if ctrl & FRCE != 0 && ctrl & CLEAR != 0 {
            return Err("a forced resus together with CLEAR");
        }
        let resussed = self.resussed && ctrl & (CLEAR | ENABLE) == ENABLE;
        let new = Resus { ctrl, resussed, since: self.since };
        let goes_on = self.watches() && (self.ctrl ^ ctrl) & TIMEOUT == 0;
        Ok(if goes_on { new } else { new.begun(now) })
    }

    /// The circuit with the first of its intervals from `now` on.
    pub(super) fn begun(self, now: Time) -> Resus {
        Resus { since: now, ..self }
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
            // 238). That was not enough on an RP2040 B1, which took a clk_sys
            // for stopped with a TIMEOUT of 2.6 of its cycles, and not of 3.3.
            let sys = self.sys_rate(now)?;
            if timeout * u128::from(sys.hz) * u128::from(reference.divider)
                < 3 * u128::from(reference.hz) * u128::from(sys.divider)
            {
                return Err("a resus TIMEOUT of less than three cycles of clk_sys");
            }
            return Ok(None);
        }
        self.resus.resussed = true;
        if !stopped {
            return Ok(Some(Time::ZERO));
        }
        // The interval that the clock stops in still has edges. The next one
        // has none.
        let interval = (timeout + 1) * u128::from(reference.divider) * PS;
        let hz = u128::from(reference.hz);
        let ran = now - self.resus.since;
        let whole = u128::from(ran.as_ps()) * hz / interval;
        let end = Time::from_ps(((whole + 2) * interval / hz) as u64);
        Ok(Some(end - ran))
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
