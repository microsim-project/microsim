//! The STM32U5's timers, from RM0456 rev 7.
//!
//! They are of ST's second [`Generation`]: the G0's with more on top, of which
//! the internal triggers from ITR4 on are modelled. The rest is refused by
//! name: dithering, the encoder modes with their index input, the pulse on
//! compare, the asymmetric dead-time and DMA bursts, which select their source
//! with DBSS. ES0587 rev 6 has no erratum of the timers.

use super::*;

const DITHERING: &str = "a timer's dithering mode (TIMx_CR1 DITHEN)";

/// TIM6 and TIM7, the basic timers (chapter 57): the G0's with dithering.
pub const TIM6: Capabilities = Capabilities {
    misses_matches: false,
    generation: Generation::Second,
    // Section 57.4.1.
    unmodelled: &[(reg::CR1, DITHEN, DITHERING)],
    ..g0::TIM6
};
