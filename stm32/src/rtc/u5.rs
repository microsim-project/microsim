//! What only the STM32U5's RTC has: RM0456 rev 7 chapter 63.

use super::{
    ALARM_SS, ALRAFCLR, CALR_BITS, G0, G0_CR_BITS, G0_REGISTERS, G0_SCR_BITS, LPCAL, Layout, SSCLR,
    SSRUF, SSRUIE, U5_MASKSS,
};
use crate::ModelledRegister;

/// The registers that the others do not have.
pub mod reg {
    pub const PRIVCFGR: u32 = 0x1C;
    pub const SECCFGR: u32 = 0x20;
    pub const SMISR: u32 = 0x58;
    pub const ALRABINR: u32 = 0x70;
    pub const ALRBBINR: u32 = 0x74;
}

/// ALRBFCLR of RTC_CR, section 63.6.7.
pub const ALRBFCLR: u32 = 1 << 28;

/// The STM32U5's, RM0456 rev 7 chapter 63.
///
/// Its RTC_WUTR and RTC_ALRMxR are "written only when WUTWF is set" and "only
/// when ALRAE is reset" (sections 63.6.6 and 63.6.16). The manual does not say
/// what comes of another write.
pub const LAYOUT: Layout = Layout {
    dbp: Some("a write to the RTC while PWR_DBPR's DBP is clear"),
    signals: true,
    direct_line: false,
    autonomous: true,
    cr_bits: G0_CR_BITS | SSRUIE | ALRAFCLR | ALRBFCLR,
    scr_bits: G0_SCR_BITS | SSRUF,
    init_erratum: None,
    writes_ignored: false,
    timers_protected: false,
    slow_wutwf: true,
    alarm_ssr_bits: U5_MASKSS | SSCLR | ALARM_SS,
    calr_bits: CALR_BITS | LPCAL,
    write_cutoff: None,
    falling_ticks: false,
    ..G0
};

/// The registers that the STM32U5's RTC has and the STM32G0's does not, with
/// their reset values after a backup domain reset. RM0456 rev 7 section 63.6.
const EXTRA_REGISTERS: [ModelledRegister; 5] = [
    ModelledRegister { name: "PRIVCFGR", offset: reg::PRIVCFGR, reset: Some(0) },
    ModelledRegister { name: "SECCFGR", offset: reg::SECCFGR, reset: Some(0) },
    ModelledRegister { name: "SMISR", offset: reg::SMISR, reset: Some(0) },
    ModelledRegister { name: "ALRABINR", offset: reg::ALRABINR, reset: Some(0) },
    ModelledRegister { name: "ALRBBINR", offset: reg::ALRBBINR, reset: Some(0) },
];

/// The registers of the STM32U5's RTC.
pub const REGISTERS: &[ModelledRegister] = &{
    let mut registers = [G0_REGISTERS[0]; G0_REGISTERS.len() + EXTRA_REGISTERS.len()];
    let mut i = 0;
    while i < registers.len() {
        registers[i] = match i.checked_sub(G0_REGISTERS.len()) {
            None => G0_REGISTERS[i],
            Some(extra) => EXTRA_REGISTERS[extra],
        };
        i += 1;
    }
    registers
};
