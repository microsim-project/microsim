//! The PY32F031's timers: PY32F031 Reference Manual V0.6 chapters 18 to 21.
//!
//! They are the PY32F040's of the same names from version C on (see
//! [`super::f040`]), but for:
//!
//! - TIM1 has the retriggerable one-pulse modes, OCxM 1000 and 1001, and the
//!   combined reset and trigger mode for them, SMS 1000 (section 18.3.16).
//! - No pin has TIM2's ETR, which comes from SYSCFG alone.
//! - TIM16 and TIM17 have no CCUS (section 21.3.2).
//!
//! The internal triggers are those of tables 18-2 and 19-2. The field TS in
//! section 18.4.3 has TIM2 as TIM1's ITR2, but Puya's example
//! `TIM1_TIM2_Cascade` takes it as ITR1, as the table has it.
// TODO: check on hardware which of TIM1's ITR1 and ITR2 is TIM2.
//!
//! In section 19.4.3 the value 111 of TIM2's TS is reserved, though its ETR has
//! its bits there. The model takes it as ETRF, as on the PY32F040.
// TODO: check on hardware.

use microsim_stm32::timer::{self, Capabilities, SMS_3};
use microsim_stm32::{Context, Description, PeripheralDescription};

use super::f040;

/// TIM1 (chapter 18).
pub const TIM1: Capabilities = Capabilities {
    // Table 18-2.
    triggers: [None, Some("TIM2_TRGO"), None, Some("TIM17_CH1")],
    // Section 18.4.3.
    smcr: 0xFFFF | SMS_3,
    // Sections 18.4.7 and 18.4.8.
    ocm_3: true,
    retriggerable: true,
    ..f040::TIM1_C
};

/// TIM2 (chapter 19).
pub const TIM2: Capabilities = Capabilities {
    // Table 19-2.
    triggers: [Some("TIM1_TRGO"), None, None, Some("TIM14_CH1")],
    // Puya's HAL writes TIMx_RCR only on the timers that have it.
    null_rcr: false,
    ..f040::TIM2
};

/// TIM14 (chapter 20). Section 20.4.3 has IC1IR and IC1IF.
pub const TIM14: Capabilities = f040::TIM14;

/// TIM16 and TIM17 (chapter 21).
pub const TIM16: Capabilities = Capabilities {
    // Section 21.3.4.
    shows_edges: true,
    ..super::TIM16
};

/// Add TIM1.
pub fn tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM1, description, cx);
}

/// Add TIM2.
pub fn tim2_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM2, description, cx);
}

/// Add TIM14.
pub fn tim14_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM14, description, cx);
}

/// Add TIM16 or TIM17.
pub fn tim16_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM16, description, cx);
}
