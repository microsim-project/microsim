//! What only the STM32U5's RTC has: RM0456 rev 7 chapter 63.

use super::{
    ADD1H, ALARM_SS, ALRAE, ALRAFCLR, ALRAIE, ALRBE, ALRBIE, BCDU, BIN, CALR_BITS, FMT, G0,
    G0_CR_BITS, G0_REGISTERS, G0_SCR_BITS, INIT, ITSE, LPCAL, Layout, Protected, REFCKON, SSCLR,
    SSRUF, SSRUIE, SUB1H, TAMPTS, TSE, TSEDGE, TSIE, U5_MASKSS, WUCKSEL, WUTE, WUTIE, reg as g0,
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

/// The registers of each function in [`Protected`] with its bits there:
/// sections 63.3.4 and 63.3.5.
const PROTECTED: &[(u32, u32, u32)] = &[
    (Protected::INIT, g0::TR, u32::MAX),
    (Protected::INIT, g0::DR, u32::MAX),
    (Protected::INIT, g0::PRER, u32::MAX),
    (Protected::INIT, g0::ICSR, INIT | BIN | BCDU),
    (Protected::INIT, g0::CR, FMT),
    (Protected::CAL, g0::SHIFTR, u32::MAX),
    (Protected::CAL, g0::CALR, u32::MAX),
    (Protected::CAL, g0::CR, ADD1H | SUB1H | REFCKON),
    (Protected::ALRA, g0::ALRMAR, u32::MAX),
    (Protected::ALRA, g0::ALRMASSR, u32::MAX),
    (Protected::ALRA, reg::ALRABINR, u32::MAX),
    (Protected::ALRA, g0::CR, ALRAE | ALRAFCLR | ALRAIE | SSRUIE),
    (Protected::ALRB, g0::ALRMBR, u32::MAX),
    (Protected::ALRB, g0::ALRMBSSR, u32::MAX),
    (Protected::ALRB, reg::ALRBBINR, u32::MAX),
    (Protected::ALRB, g0::CR, ALRBE | ALRBFCLR | ALRBIE),
    (Protected::WUT, g0::WUTR, u32::MAX),
    (Protected::WUT, g0::CR, WUTE | WUTIE | WUCKSEL),
    (Protected::TS, g0::TSTR, u32::MAX),
    (Protected::TS, g0::TSDR, u32::MAX),
    (Protected::TS, g0::TSSSR, u32::MAX),
    (Protected::TS, g0::CR, TAMPTS | ITSE | TSE | TSIE | TSEDGE),
];

/// The bits of the register at `offset` that those without the rights to
/// `functions`, a set of the bits in [`Protected`], do not read or write.
/// `by_privilege` says which rights those are.
///
/// Sections 63.3.4 and 63.3.5: with SEC or PRIV, all but some of the registers
/// can be read with the rights only, and of those RTC_MISR only without
/// privilege. What initialises or calibrates the calendar "can be read in
/// secure and nonsecure mode", and by unprivileged code, if only that is
/// protected.
pub fn hidden(offset: u32, reads: bool, functions: u32, by_privilege: bool) -> u32 {
    // The model has whom RTC_WPR takes keys from.
    if offset == g0::WPR {
        return 0;
    }
    if functions & Protected::ALL != 0 {
        let is_open = match offset {
            g0::TR | g0::DR | g0::SSR | g0::PRER | g0::CALR => reads,
            g0::MISR => reads && !by_privilege,
            _ => false,
        };
        return if is_open { 0 } else { u32::MAX };
    }
    let open = if reads { Protected::INIT | Protected::CAL } else { 0 };
    let functions = functions & !open;
    if matches!(offset, g0::SR | g0::MISR | reg::SMISR | g0::SCR) {
        return Protected::flags(functions);
    }
    let bits =
        PROTECTED.iter().filter(|(function, at, _)| *at == offset && functions & function != 0);
    bits.fold(0, |all, (.., bits)| all | bits)
}

/// The STM32U5's, RM0456 rev 7 chapter 63.
///
/// Its RTC_WUTR and RTC_ALRMxR are "written only when WUTWF is set" and "only
/// when ALRAE is reset" (sections 63.6.6 and 63.6.16). The manual does not say
/// what comes of another write.
pub const LAYOUT: Layout = Layout {
    dbp: Some("a write to the RTC while PWR_DBPR's DBP is clear"),
    signals: true,
    direct_line: None,
    autonomous: true,
    cr_bits: G0_CR_BITS | SSRUIE | ALRAFCLR | ALRBFCLR,
    scr_bits: G0_SCR_BITS | SSRUF,
    init_erratum: None,
    writes_ignored: false,
    timers_protected: false,
    slow_wutwf: true,
    alarm_ssr_bits: U5_MASKSS | SSCLR | ALARM_SS,
    calr_bits: CALR_BITS | LPCAL,
    shifts: true,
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
