//! The clock tree as the peripherals see it. The chip owns it, in
//! [`crate::Shared`]: RCC sets it, FLASH's wait states limit it, and other
//! peripherals run on its clocks.
//!
//! The chip's clock, which the core and every peripheral count, is HCLK.
//! An APB peripheral runs on PCLK, HCLK divided by the APB prescaler, so a
//! PCLK cycle is that many HCLK cycles.
// TODO: on hardware, which HCLK edges the PCLK edges fall on after the
// prescaler changes. The model counts PCLK cycles from wherever a
// peripheral starts counting.

use microsim_core::PeripheralFault;

#[derive(Clone, Debug)]
pub struct Clocks {
    hclk: u64,
    apb_divider: u64,
    /// FLASH_ACR LATENCY: wait states on a flash read.
    flash_latency: u32,
    /// Peripherals running now whose timing counts PCLK cycles.
    on_pclk: u32,
}

/// The highest HCLK frequency for a number of flash wait states (RM0490 rev 6
/// table 14).
fn max_hclk(latency: u32) -> u64 {
    match latency {
        0 => 24_000_000,
        _ => 48_000_000,
    }
}

/// What a clock faster than the flash allows is not.
pub(crate) const TOO_FAST: &str = "an HCLK frequency above what FLASH_ACR LATENCY allows (RM0490 rev 6 table 14), at which flash reads fail";

impl Clocks {
    /// The clocks after reset: HCLK at `hclk`, PCLK the same, no flash
    /// wait states.
    pub fn new(hclk: u64) -> Clocks {
        assert!(hclk <= max_hclk(0), "the reset clock needs no flash wait states");
        Clocks { hclk, apb_divider: 1, flash_latency: 0, on_pclk: 0 }
    }

    pub fn hclk(&self) -> u64 {
        self.hclk
    }

    /// HCLK cycles per PCLK cycle.
    pub fn apb_divider(&self) -> u64 {
        self.apb_divider
    }

    pub fn flash_latency(&self) -> u32 {
        self.flash_latency
    }

    /// Change HCLK, if the flash keeps up with it.
    pub fn set_hclk(&mut self, hz: u64) -> Result<(), PeripheralFault> {
        if hz > max_hclk(self.flash_latency) {
            return Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        }
        self.hclk = hz;
        Ok(())
    }

    /// Change the flash wait states, if they are enough for HCLK.
    pub fn set_flash_latency(&mut self, latency: u32) -> Result<(), PeripheralFault> {
        if self.hclk > max_hclk(latency) {
            return Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        }
        self.flash_latency = latency;
        Ok(())
    }

    /// Change the APB prescaler, unless a peripheral is counting PCLK
    /// cycles.
    pub fn set_apb_divider(&mut self, divider: u64) -> Result<(), PeripheralFault> {
        if divider != self.apb_divider && self.on_pclk > 0 {
            // A USART, a timer or the WWDG works out its timing in HCLK cycles
            // from the divider when it starts, so a change would go unnoticed.
            return Err(PeripheralFault::Unmodelled {
                what: "changing the APB prescaler while a peripheral counts PCLK cycles",
            });
        }
        self.apb_divider = divider;
        Ok(())
    }

    /// A peripheral on PCLK starts or stops running: while any does, the
    /// APB prescaler stays as it is.
    pub fn hold_pclk(&mut self, running: bool) {
        if running {
            self.on_pclk += 1;
        } else {
            self.on_pclk =
                self.on_pclk.checked_sub(1).expect("a peripheral stops only after it started");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RM0490 rev 6 table 14: up to 24 MHz with no wait state, up to 48 MHz
    /// with one.
    #[test]
    fn hclk_is_limited_by_the_flash_wait_states() {
        let mut clocks = Clocks::new(12_000_000);
        let too_fast = Err(PeripheralFault::Unmodelled { what: TOO_FAST });
        assert_eq!(clocks.set_hclk(24_000_000), Ok(()));
        assert_eq!(clocks.set_hclk(48_000_000), too_fast);
        assert_eq!(clocks.set_flash_latency(1), Ok(()));
        assert_eq!(clocks.set_hclk(48_000_000), Ok(()));
        assert_eq!(clocks.set_flash_latency(0), too_fast);
        assert_eq!((clocks.hclk(), clocks.flash_latency()), (48_000_000, 1));
    }

    /// The APB prescaler may not change while a peripheral counts PCLK cycles.
    ///
    /// The USARTs work out their bit lengths from it, and the timers their
    /// counter clock.
    #[test]
    fn the_apb_prescaler_stays_while_a_peripheral_counts_pclk() {
        let mut clocks = Clocks::new(12_000_000);
        clocks.hold_pclk(true);
        let refusal = PeripheralFault::Unmodelled {
            what: "changing the APB prescaler while a peripheral counts PCLK cycles",
        };
        assert_eq!(clocks.set_apb_divider(2), Err(refusal));
        assert_eq!(clocks.set_apb_divider(1), Ok(()), "keeping it is fine");
        clocks.hold_pclk(false);
        assert_eq!(clocks.set_apb_divider(2), Ok(()));
        assert_eq!(clocks.apb_divider(), 2);
    }
}
