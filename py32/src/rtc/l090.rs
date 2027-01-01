//! The PY32L090's RTC, a calendar where the others have a counter: PY32L090
//! Reference Manual (Chinese) V0.2 chapter 27, cited here as RM, and PY32T090
//! Reference Manual V0.3 chapter 28, whose text is the same.
//!
//! Its registers are laid out as the STM32G0's, and the model is that one,
//! [`microsim_stm32::rtc`], with the times that Puya's manual gives:
//!
//! - INITF rises about 3 cycles of RTCCLK after INIT is set, and the calendar
//!   counts 4 after it is cleared (section 27.3.8.3). The model has the third
//!   edge, and the fourth.
//! - ALRAWF, ALRBWF and WUTWF follow the enables of the alarms and the wake-up
//!   timer 3 cycles later (section 27.6.4). The model clears ALRAWF and ALRBWF
//!   at once, and a write to an alarm's registers while its flag is clear is a
//!   fault.
//! - TSF is set within 4 cycles of ck_apre after an event (section 27.3.14).
//!   The model has the second, as on the STM32G0, and the third for a tamper
//!   event.
//! - The shadow registers are updated within 4 cycles of RTCCLK after Stop and
//!   Standby mode (section 27.3.5).
//!
//! Shifts (RTC_SHIFTR), ADD1H, SUB1H and the smooth calibration are as on the
//! STM32U5. ADD1H and SUB1H change the hour with the next second (section
//! 27.6.7).
//!
//! Sources disagree on how often the calendar is copied to the shadow
//! registers. The PY32L090's manual has it at every other cycle of RTCCLK in
//! sections 27.3.5 and 27.3.9, and the PY32T090's at every cycle in section
//! 28.3.5 and at every other one in section 28.3.9. The model copies at every
//! edge.
//!
//! The first WUTF should come between WUT and WUT + 1 cycles of ck_wut after
//! WUTE is set (section 27.6.6). The model adds the 3 cycles of RTCCLK that
//! section 27.3.8.4 has a change of RTC_CR take.
// TODO: measure on hardware all of these times.
//!
//! RTC_TS and RTC_OUT are both on PA8, which the RTC has whatever the GPIO's
//! setup (section 27.3.3). OSEL or TAMPOE puts TAMPALRM there, and otherwise
//! COE puts CALIB. The detection sees PA8 while TSE is clear too, as the
//! STM32G0's does on a pad of its RTC domain: setting TSE at the active level
//! takes no timestamp. A port reads 0 for a pin that the RTC drives.
// TODO: measure on hardware both of the last.
//!
//! The RTC is in the backup domain, which a system reset and Standby mode leave
//! alone (section 27.3.10), and its registers take writes only with PWR_CR1's
//! DBP. RCC has no bit that gates its bus clock. Its interrupt wakes the chip
//! from Stop mode through EXTI's line 20, and from Standby mode through PWR, on
//! the LSE or the LSI (section 27.5).
//!
//! Not modelled, and a fault: the reference clock (REFCKON), the timestamp of
//! the switch to VBAT (ITSE), an output on PA8 while RTC_TS or TAMP_IN is on,
//! and what the shared model refuses.

use microsim_stm32::rtc::calibration::CALR_BITS;
use microsim_stm32::rtc::{self, G0, Layout, OUT2EN};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers, with their reset values after a backup domain reset.
pub const REGISTERS: &[ModelledRegister] = rtc::G0_REGISTERS;

const LAYOUT: Layout = Layout {
    // RM section 10.2.4.3.
    direct_line: Some((
        20,
        "Stop mode with an interrupt of the RTC on and its line 20 masked in EXTI_IMR and \
         EXTI_EMR, so that it does not wake the chip",
    )),
    // Section 27.3.9: never below RTCCLK.
    min_pclk: (1, "PCLK below RTCCLK, which the manual rules out"),
    // Section 27.6.7.
    cr_bits: G0.cr_bits & !OUT2EN,
    init_erratum: None,
    // Sections 27.6.4 and 27.6.14: an alarm's registers take writes only while
    // its flag is set or in initialisation mode.
    alarm_write_flags: true,
    writes_ignored: false,
    write_cutoff: None,
    falling_ticks: false,
    calr_bits: CALR_BITS,
    shifts: true,
    sync_edges: 3,
    ..G0
};

/// Add the RTC.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    rtc::add(&LAYOUT, description, chip, cx);
}

#[cfg(test)]
mod tests;
