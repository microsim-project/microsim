//! The supply voltage of a chip whose flash needs more wait states at a lower
//! one, such as the STM32F4: RM0383 rev 4 table 5.
//!
//! The voltage picks the range of [`crate::clocks::FlashLimits`] that limits
//! HCLK. RCC and FLASH look at it as they change HCLK or the wait states. A
//! chip that is given no voltage, such as one on a test bench of its own, is in
//! range 1.
// TODO: follow a supply that falls while HCLK and the wait states stay.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;

use crate::Shared;

/// VDD in microvolts, if the chip has a voltage.
pub fn vdd(cx: &BusCx) -> Option<i64> {
    let rails = cx.shared::<Shared>().rails?;
    Some((cx.nets.voltage(rails.vcc, rails.gnd)? * 1e6).round() as i64)
}

/// Take the voltage range that VDD is in, or refuse it if HCLK is too fast for
/// it.
pub fn follow(cx: &mut BusCx) -> Result<(), PeripheralFault> {
    let range = match vdd(cx) {
        Some(..2_100_000) => 4,
        Some(..2_400_000) => 3,
        Some(..2_700_000) => 2,
        _ => 1,
    };
    cx.shared_mut::<Shared>().clocks.set_range(range)
}
