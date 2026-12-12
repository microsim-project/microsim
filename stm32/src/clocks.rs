//! The clock tree as the peripherals see it, shared between RCC, which
//! sets it, FLASH, whose wait states limit it, and the peripherals that
//! run on its clocks.
//!
//! The chip's clock, which the core and every peripheral count, is HCLK.
//! An APB peripheral runs on PCLK, HCLK divided by the APB prescaler, so a
//! PCLK cycle is that many HCLK cycles.
// TODO: on hardware, which HCLK edges the PCLK edges fall on after the
// prescaler changes. The model counts PCLK cycles from wherever a
// peripheral starts counting.

use std::cell::RefCell;
use std::rc::Rc;

use microsim_core::Fault;

#[derive(Clone, Debug)]
pub struct Clocks(Rc<RefCell<State>>);

#[derive(Debug)]
struct State {
    hclk: u64,
    apb_divider: u64,
    /// FLASH_ACR LATENCY: wait states on a flash read.
    flash_latency: u32,
    /// Peripherals running now whose timing counts PCLK cycles.
    on_pclk: u32,
}

/// The highest HCLK frequency for a number of flash wait states (RM0490
/// table 14).
fn max_hclk(latency: u32) -> u64 {
    match latency {
        0 => 24_000_000,
        _ => 48_000_000,
    }
}

const TOO_FAST: Fault = Fault::Unmodelled {
    what: "an HCLK frequency above what FLASH_ACR LATENCY allows (RM0490 table 14), at which flash reads fail",
};

impl Clocks {
    /// The clocks after reset: HCLK at `hclk`, PCLK the same, no flash
    /// wait states.
    pub fn new(hclk: u64) -> Clocks {
        assert!(hclk <= max_hclk(0), "the reset clock needs no flash wait states");
        Clocks(Rc::new(RefCell::new(State { hclk, apb_divider: 1, flash_latency: 0, on_pclk: 0 })))
    }

    pub fn hclk(&self) -> u64 {
        self.0.borrow().hclk
    }

    /// HCLK cycles per PCLK cycle.
    pub fn apb_divider(&self) -> u64 {
        self.0.borrow().apb_divider
    }

    pub fn flash_latency(&self) -> u32 {
        self.0.borrow().flash_latency
    }

    /// Change HCLK, if the flash keeps up with it.
    pub fn set_hclk(&self, hz: u64) -> Result<(), Fault> {
        let mut state = self.0.borrow_mut();
        if hz > max_hclk(state.flash_latency) {
            return Err(TOO_FAST);
        }
        state.hclk = hz;
        Ok(())
    }

    /// Change the flash wait states, if they are enough for HCLK.
    pub fn set_flash_latency(&self, latency: u32) -> Result<(), Fault> {
        let mut state = self.0.borrow_mut();
        if state.hclk > max_hclk(latency) {
            return Err(TOO_FAST);
        }
        state.flash_latency = latency;
        Ok(())
    }

    /// Change the APB prescaler, unless a peripheral is counting PCLK
    /// cycles.
    pub fn set_apb_divider(&self, divider: u64) -> Result<(), Fault> {
        let mut state = self.0.borrow_mut();
        if divider != state.apb_divider && state.on_pclk > 0 {
            // A peripheral works out its timing in HCLK cycles from the
            // divider when it starts, so a change would go unnoticed.
            return Err(Fault::Unmodelled {
                what: "changing the APB prescaler while a USART is enabled",
            });
        }
        state.apb_divider = divider;
        Ok(())
    }

    /// A peripheral on PCLK starts or stops running: while any does, the
    /// APB prescaler stays as it is.
    pub fn hold_pclk(&self, running: bool) {
        let mut state = self.0.borrow_mut();
        if running {
            state.on_pclk += 1;
        } else {
            state.on_pclk =
                state.on_pclk.checked_sub(1).expect("a peripheral stops only after it started");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RM0490 table 14: up to 24 MHz with no wait state, up to 48 MHz with
    /// one.
    #[test]
    fn hclk_is_limited_by_the_flash_wait_states() {
        let clocks = Clocks::new(12_000_000);
        assert_eq!(clocks.set_hclk(24_000_000), Ok(()));
        assert_eq!(clocks.set_hclk(48_000_000), Err(TOO_FAST));
        assert_eq!(clocks.set_flash_latency(1), Ok(()));
        assert_eq!(clocks.set_hclk(48_000_000), Ok(()));
        assert_eq!(clocks.set_flash_latency(0), Err(TOO_FAST));
        assert_eq!((clocks.hclk(), clocks.flash_latency()), (48_000_000, 1));
    }

    #[test]
    fn the_apb_prescaler_stays_while_a_peripheral_counts_pclk() {
        let clocks = Clocks::new(12_000_000);
        clocks.hold_pclk(true);
        assert!(clocks.set_apb_divider(2).is_err());
        assert_eq!(clocks.set_apb_divider(1), Ok(()), "keeping it is fine");
        clocks.hold_pclk(false);
        assert_eq!(clocks.set_apb_divider(2), Ok(()));
        assert_eq!(clocks.apb_divider(), 2);
    }
}
