//! The power controller, PWR: PY32F030 Reference Manual V1.6 chapter 6.
//!
//! PWR_CR1's DBP lets RCC_BDCR and the RTC's registers be written (sections
//! 8.6.18 and 24.3.1). Section 6.6 has a power reset alone put the registers
//! back, so DBP stays set through a system reset.
// TODO: measure on hardware: whether a system reset clears DBP. Section 6.6.1
// has PWR_CR1 "reset by POR", but says of DBP "After reset, the RTC is
// write-protected".
//!
//! Deep sleep is Stop mode (section 6.3), which turns off the PLL, the HSI and
//! the HSE. HCLK and PCLK stop, and with them the core, SysTick and the
//! peripherals of [`stops`], which hold where they were. The LSI and the LSE
//! run on as they are enabled, and so do the IWDG, the RTC and the LPTIM on
//! them. The pins keep their levels.
//!
//! An interrupt from an EXTI line wakes the chip: of a pin, or of the RTC or
//! the LPTIM through the direct lines 19 and 29. The chip wakes on HSISYS (see
//! [`crate::rcc`]). The core runs again after "LPR to MR wakeup time + HSI
//! wakeup time + Flash wakeup time" (table 6-5): MRRDY_TIME, if LPR had the
//! low-power regulator supply the chip, the HSI's start-up, and FLS_SLPTIME.
//! HSION_CTRL starts the HSI together with the main regulator, not after it.
//! The voltages that VOS and SRAM_RETV select change nothing in the model. The
//! chip clears VOS as it wakes (section 5.3).
// TODO: measure on hardware: the wake-up time. The model adds up what the
// manual lists. Datasheet V1.8 table 5-10 gives 3.5 us with the main regulator
// and 6 us with the low-power one, but not the settings, and the sum is that
// for the low-power regulator with FLS_SLPTIME at 2 us. Also when HCLK reaches
// the peripherals as the chip wakes (the model: as the core runs), and whether
// HSION_CTRL matters without LPR (the model: no).
//!
//! The PY32F002B's PWR has no MRRDY_TIME, VOS and DBP, and no voltage detector
//! (PY32F002B Reference Manual V1.0 section 6.6). The PY32F002B-C's lacks
//! BIAS_CR and BIAS_CR_SEL too (PY32F002B-C Reference Manual V1.0 section 6.6).
//! The PY32L020's is that one with SRAM_RETV_DLP and a deep low-power regulator
//! (PY32L020 Reference Manual V1.3 section 6.6.1).
//! The PY32F040's lacks BIAS_CR, MRRDY_TIME and SRAM_RETV, and has two bits of
//! VOS (PY32F040 Reference Manual V0.2 section 6.6). The PY32F031's has none of
//! these and no HSION_CTRL, and the chip sets SRAM_RETV_CTRL and clears LPR as
//! it wakes (PY32F031 Reference Manual V0.6 section 6.6.1).
//!
//! # The PY32F032
//!
//! Its registers have a layout of their own, and a system reset clears the two
//! control registers (PY32F032 Reference Manual, Chinese V0.3, sections 6.4.1
//! and 6.4.2). VR_MODE selects the regulator, and Stop mode takes the deep
//! low-power one alone (the note above table 6-2). The chip wakes with the main
//! regulator on, and VR_MODE stays as it was. MR_RDY in PWR_SR is 1 while
//! VR_MODE selects the main regulator (section 6.4.3). Low-power run mode is in
//! [`low_power_run`].
//!
//! The voltage detector's output passes the filter with PVD_OUT_SEL at 1 alone,
//! and it has no input at a pin. PVDL locks PVDT too.
//!
//! A fault: FLSSLP_CTRL, which is for a chip that wakes into low-power run
//! mode, a PVDT that changes while the detector is
//! on, which the manual rules out, and an MR_VSEL other than the one after
//! reset. The manual does not agree with itself on what that selects: section
//! 6.4.1 has 01, the reset value, as the lower voltage for up to 16 MHz, and
//! section 5.2.2 has mode 2 as the higher one for up to 72 MHz.
// TODO: check on hardware what MR_VSEL does, and whether VR_MODE still reads as
// the deep low-power regulator after Stop mode.
//!
//! # Deep_stop mode
//!
//! With LPR at 10, the PY32L020's deep sleep is Deep_stop mode, which is "the
//! same as the Stop mode, but requires a longer wake-up time" (PY32L020
//! Reference Manual V1.3 section 6.1.1). SRAM_RETV_DLP changes nothing in the
//! model, as SRAM_RETV does not. A pin, NRST and the LPTIM on the LSE wake the
//! chip.
//!
//! The manual lists the watchdog too, "clock source is LSE", but nothing in it
//! selects that clock: figure 18-1 and the clock tree in section 8.2 have the
//! LSI alone. Table 6-2 has the peripherals in Stop mode with the main and the
//! low-power regulator, and not with this one. So the watchdog, the LPTIM on
//! the LSI, a comparator and the LSE's clock security system refuse Deep_stop
//! mode while they are on, but for a watchdog that IWDG_STOP freezes.
// TODO: check on hardware whether those work in Deep_stop mode.
//!
//! # What Stop mode refuses
//!
//! A peripheral that Stop mode would leave in a state the model does not have
//! refuses it, by its own name. Table 6-5 has the chip ignore Stop mode
//! while an EXTI line, the RTC's alarm or a peripheral's interrupt is pending,
//! and that is refused too, unless the interrupt is enabled in the NVIC: then
//! the core does not go to sleep at all.
//!
//! The voltage detector (section 5.4.2) compares VCC with the threshold that
//! PVDT selects, a parameter of the chip's description, and 0.1 V less once VCC
//! is above it. With SRCSEL it compares PB7 with VREFINT, without a hysteresis.
//! PVDO, and EXTI's line 16 with it, is high while the voltage is below, so a
//! falling voltage is a rising edge (figure 5-3). With FLTEN, the output
//! changes once the comparison has held for the clocks of FLT_TIME, from the
//! next edge on. RCC_CCIPR's PVDSEL makes that clock PCLK or the LSI or the
//! LSE. The detector goes on through Stop mode and through a system reset,
//! which leaves PWR_CR2 alone but has the filter count PCLK.
// TODO: measure on hardware: how long the detector takes to start (the model:
// no time), whether PB7 has a hysteresis ("including rising and falling
// thresholds", section 6.6.2), and whether the detector works while PWREN is
// clear (the model: yes).
//!
//! Not modelled, and a fault: the regulator's bias from BIAS_CR (BIAS_CR_SEL),
//! reserved bits and values, byte accesses, which section 6.6 rules out, and
//! accesses with the clock disabled in RCC. So are a change of the detector's
//! filter while the detector is on, of PCLK's divider while the filter counts
//! PCLK, and Stop mode while the filter counts PCLK,
//! which stops. So is Stop mode with FLS_SLPTIME at 11, and on the PY32F031 at
//! 01, for code that wakes in the SRAM and leaves the flash alone for 3 us, as
//! the model does not check that it does.

use microsim_core::PeripheralFault;
use microsim_core::chip::DomainId;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::{Time, first};
use microsim_stm32::gate::{self, Gate};
use microsim_stm32::rcc::lanes;
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use self::low_power_run::{Flag, LPRUN};
pub(crate) use self::pvd::HYSTERESIS;
use self::pvd::Pvd;
use crate::Description;
use crate::rcc::{F032_HSI, HSI};

mod pvd;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SR: u32 = 0x14;
    /// The PY32F032's PWR_SR.
    pub const F032_SR: u32 = 0x10;
}

// PWR_CR1, section 6.6.1.
const BIAS_CR: u32 = 0xF;
const BIAS_CR_SEL: u32 = 1 << 4;
const DBP: u32 = 1 << 8;
const VOS: u32 = 1 << 9;
const MRRDY_TIME: u32 = 0b11 << 10;
const FLS_SLPTIME: u32 = 0b11 << 12;
const LPR: u32 = 1 << 14;
/// The upper bit of LPR on the PY32L020: Deep_stop mode.
const DEEP: u32 = 1 << 15;
const HSION_CTRL: u32 = 1 << 19;
const STOP_BITS: u32 = VOS | MRRDY_TIME | FLS_SLPTIME | LPR | HSION_CTRL;
const SRAM_RETV: u32 = 0b111 << 16;
const CR1_RESET: u32 = 0x0003_0000;

/// What PWR of a chip of the series has in PWR_CR1.
#[derive(Clone, Copy)]
struct Traits {
    /// The registers have the PY32F032's layout.
    f032: bool,
    /// The bits that are not reserved. The others keep their reset values.
    bits: u32,
    reset: u32,
    /// HSION_CTRL, or 0 without one.
    hsion_ctrl: u32,
    /// The frequencies of the HSI.
    hsi: [u64; 6],
    /// How long the main regulator takes to be ready after the low-power one,
    /// with PWR_CR1 at a value.
    regulator: fn(u32) -> Time,
    /// The same after the deep low-power regulator, with the HSI at a
    /// frequency, on a chip that has it.
    deep_regulator: Option<fn(u64) -> Time>,
    /// What the datasheet's wake-up time has beyond the times of the regulator,
    /// the HSI and the flash, with the HSI at a frequency.
    wake_up: fn(u64) -> Time,
    /// How much of the HSI's and the flash's times go by at once.
    overlap: Time,
    /// The values of SRAM_RETV below this one are reserved.
    least_retention: u32,
    /// The bits that the chip clears and those that it sets as it wakes.
    clears: u32,
    sets: u32,
    /// The microseconds that the flash takes to wake, by FLS_SLPTIME, and the
    /// lowest odd value that is for code that leaves the flash alone.
    flash: [u64; 4],
    without_flash: u32,
}

/// Section 6.6.1.
const F030: Traits = Traits {
    f032: false,
    hsion_ctrl: HSION_CTRL,
    hsi: HSI,
    bits: BIAS_CR | BIAS_CR_SEL | DBP | STOP_BITS | SRAM_RETV,
    reset: CR1_RESET,
    regulator: |cr1| Time::from_us(2 + u64::from((cr1 & MRRDY_TIME) >> 10)),
    deep_regulator: None,
    wake_up: |_| Time::ZERO,
    overlap: Time::ZERO,
    least_retention: 0b011,
    clears: VOS,
    sets: 0,
    flash: [5, 2, 3, 0],
    without_flash: 0b11,
};

/// Section 6.6.1 of the PY32F040 Reference Manual, Chinese V0.4. The older
/// English V0.2 differs in one thing: it has 5 us for FLS_SLPTIME at 00, as the
/// PY32F030's manual does. The Chinese one has 1 us, and only that fits the
/// datasheet, whose shortest wake-up is 3 us with the 2 us of the HSI (table
/// 5-15).
///
/// PY32F040 Datasheet V1.1 table 5-11 has the chip wake in 3 us with the HSI at
/// 24 MHz and in 4.5 us at 8 MHz, and with the low-power regulator in 6 us and
/// 7 us. The model takes the difference of 1.5 us for a number of the HSI's
/// cycles, which is 18, and the times with the low-power regulator for rounded:
/// 2.75 us more gives 5.75 us and 7.25 us.
// TODO: measure on hardware the times with the HSI at other frequencies.
const F040: Traits = Traits {
    bits: DBP | F040_VOS | FLS_SLPTIME | LPR | HSION_CTRL,
    reset: 0,
    regulator: |_| Time::from_ns(2_750),
    wake_up: |hsi| Time::from_ps(18_000_000_000_000 / hsi),
    overlap: Time::from_ns(750),
    least_retention: 0,
    clears: F040_VOS,
    flash: [1, 2, 3, 0],
    ..F030
};
const F040_VOS: u32 = 0b11 << 9;

/// PY32F031 Reference Manual V0.6 section 6.6.1. LPR has bit 15 too, which is 1
/// for reserved values only. FLS_SLPTIME is for code in the SRAM at 01 too.
///
/// PY32F031 Datasheet V1.1 table 5-12 has the chip wake in 6.5 us with the HSI
/// at 24 MHz and in 9.4 us at 8 MHz, and in 3.7 us more with the low-power
/// regulator. The model takes the difference of 2.9 us for a number of the
/// HSI's cycles, which is 34.8. That leaves 5.05 us, 1.85 us less than the 1.9
/// us of the HSI (table 5-17) and the 5 us of the flash (FLS_SLPTIME at 00)
/// together.
// TODO: measure on hardware the times with the HSI at other frequencies.
const F031: Traits = Traits {
    bits: DBP | FLS_SLPTIME | LPR | SRAM_RETV_CTRL,
    reset: SRAM_RETV_CTRL,
    regulator: |_| Time::from_ns(3_700),
    wake_up: |hsi| Time::from_ps(34_800_000_000_000 / hsi),
    overlap: Time::from_ns(1_850),
    least_retention: 0,
    clears: LPR,
    sets: SRAM_RETV_CTRL,
    without_flash: 0b01,
    ..F030
};
const SRAM_RETV_CTRL: u32 = 1 << 18;

/// PY32F021 Reference Manual (Chinese) V0.5 section 6.6.1.
///
/// PY32F021 Datasheet (Chinese) V0.5 table 5-10 has the chip wake in the
/// PY32F031's 6.5 us and 10.2 us with the HSI at 24 MHz, but table 5-13 has the
/// HSI start in 2 us and not in 1.9 us. The datasheet gives no time for another
/// frequency, for which the model takes the PY32F031's.
const F021: Traits = Traits { overlap: Time::from_ns(1_950), ..F031 };

/// PY32F032 Reference Manual (Chinese) V0.3 section 6.4.1.
///
/// PY32F032 Datasheet V0.11 table 5-13 has the chip wake in 15 us with the HSI
/// at 8 MHz, whatever DLPR_VSEL is, and in 10 us with HSION_CTRL at 1 and
/// FLS_SLPTIME at 10, which is 1 us. The model takes the 15 us for those with
/// HSION_CTRL at 0 and FLS_SLPTIME at 00, which is 3 us. Of the difference,
/// 2 us are the flash's, and 3 us then the regulator's, which the HSI's 5 us
/// (table 5-18) do not go on top of with HSION_CTRL. That leaves 4 us.
// TODO: measure on hardware the times with other settings, and with the HSI at
// other frequencies.
const F032: Traits = Traits {
    f032: true,
    hsion_ctrl: F032_HSION_CTRL,
    hsi: F032_HSI,
    bits: LPMS | DBP | VR_MODE | FLS_SLPTIME | LPR_VSEL | DLPR_VSEL | F032_HSION_CTRL,
    reset: F032_CR1_RESET,
    regulator: |_| Time::from_us(3),
    wake_up: |_| Time::from_us(4),
    overlap: Time::ZERO,
    clears: 0,
    flash: [3, 5, 1, 0],
    ..F030
};
const F032_CR1_RESET: u32 = 0x0201_0000;
const LPMS: u32 = 0b111;
const VR_MODE: u32 = 0b11 << 9;
const VR_MODE_DLPR: u32 = 0b10 << 9;
const MR_VSEL: u32 = 0b11 << 16;
const LPR_VSEL: u32 = 0b11 << 18;
const DLPR_VSEL: u32 = 0b11 << 20;
const FLSSLP_CTRL: u32 = 1 << 24;
const F032_HSION_CTRL: u32 = 1 << 25;

/// PY32F002B Reference Manual V1.0 section 6.6.1: DBP, VOS and MRRDY_TIME are
/// reserved, and SRAM_RETV is bit 17 alone. LPR has bit 15 too, which is 1 for
/// reserved values only.
///
/// PY32F002B Datasheet V1.8 table 5-10 has the chip wake in 11 us with the
/// low-power regulator and in 7.4 us with the main one. The difference is the
/// regulator's. Of the 7.4 us, 2 us are the HSI's (table 5-14) and 5 us the
/// flash's (FLS_SLPTIME at 00).
const F002B: Traits = Traits {
    bits: BIAS_CR | BIAS_CR_SEL | FLS_SLPTIME | LPR | HSION_CTRL | 1 << 17,
    reset: F002B_CR1_RESET,
    regulator: |_| Time::from_ns(3_600),
    wake_up: |_| Time::from_ns(400),
    overlap: Time::ZERO,
    least_retention: 0b011,
    ..F030
};
const F002B_CR1_RESET: u32 = 0x0007_0000;

/// PY32F002B-C Reference Manual V1.0 section 6.6.1: BIAS_CR and BIAS_CR_SEL are
/// reserved too, and SRAM_RETV may be 0.
///
/// PY32F002B-C Datasheet V1.1 table 5-10 has the chip wake in 7.4 us with the
/// HSI at 24 MHz and in 6.6 us at 48 MHz, and in 3.6 us more with the low-power
/// regulator. The model takes the difference of 0.8 us for a number of the
/// HSI's cycles, which is 38.4. That leaves 5.8 us, 1.2 us less than the 2 us
/// of the HSI (table 5-14) and the 5 us of the flash (FLS_SLPTIME at 00)
/// together.
// TODO: measure on hardware the times with the HSI at 4 and 8 MHz.
const F002B_C: Traits = Traits {
    bits: FLS_SLPTIME | LPR | HSION_CTRL | 1 << 17,
    reset: F002B_C_CR1_RESET,
    wake_up: |hsi| Time::from_ps(38_400_000_000_000 / hsi),
    overlap: Time::from_ns(1_200),
    least_retention: 0,
    ..F002B
};
const F002B_C_CR1_RESET: u32 = 0x0002_0000;

/// PY32L020 Reference Manual V1.3 section 6.6.1: SRAM_RETV_DLP is there too,
/// and FLS_SLPTIME is for code in the SRAM at 01 too.
///
/// PY32L020 Datasheet V2.0 table 5-11 has the PY32F002B-C's times, and has the
/// chip wake from Deep_stop mode in 337.3 us with the HSI at 24 MHz and in
/// 320.3 us at 48 MHz. That is 329.9 us and 313.7 us more than with the main
/// regulator. The model takes the difference of 16.2 us between the two for a
/// number of the HSI's cycles too, which is 777.6.
// Section 6.6.1 prints LPR at 01 for both low-power regulators. The datasheet
// and Puya's drivers have 10 for the deep one.
//
// The table of the register has SRAM_RETV_DLP at 1 after reset, and the
// register's reset value at 0. TODO: check on hardware.
const L020: Traits = Traits {
    bits: FLS_SLPTIME | LPR | DEEP | HSION_CTRL | SRAM_RETV_DLP | 1 << 17,
    deep_regulator: Some(|hsi| Time::from_ns(297_500) + Time::from_ps(777_600_000_000_000 / hsi)),
    without_flash: 0b01,
    ..F002B_C
};
const SRAM_RETV_DLP: u32 = 1 << 18;

/// Section 6.6.2.
const CR2_RESET: u32 = 0x0000_0500;

// PWR_SR, section 6.6.3.
const PVDO: u32 = 1 << 11;
// The PY32F032's, PY32F032 Reference Manual (Chinese) V0.3 section 6.4.3.
const MR_RDY: u32 = 1 << 9;
const LPRUN2RUN_RDY: u32 = 1 << 11;
const F032_PVDO: u32 = 1 << 16;

/// The registers of PWR.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(CR1_RESET) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(CR2_RESET) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
];

/// The registers of PWR on the PY32F040.
pub const F040_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(F040.reset) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(CR2_RESET) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
];

/// The registers of PWR on the PY32F031.
pub const F031_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(F031.reset) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(CR2_RESET) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
];

/// The registers of PWR on the PY32F032.
pub const F032_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(F032_CR1_RESET) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(CR2_RESET) },
    ModelledRegister { name: "SR", offset: reg::F032_SR, reset: Some(MR_RDY) },
];

/// The registers of PWR on the PY32F002B.
pub const F002B_REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(F002B_CR1_RESET) }];

/// The registers of PWR on the PY32F002B-C.
pub const F002B_C_REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(F002B_C_CR1_RESET) }];

/// Whether a peripheral of `kind` runs on HCLK or PCLK alone, so that Stop mode
/// freezes it (table 6-2).
///
/// The others stay on the chip's clock, which goes on in Stop mode as a measure
/// of time.
pub fn stops(kind: &str) -> bool {
    let kind = common_kind(kind);
    kind.starts_with("tim")
        || matches!(kind, "pwm" | "adc" | "usart" | "uart" | "spi" | "i2c" | "dma" | "wwdg" | "led")
}

/// Whether the model of a `kind` of peripheral stands still without its clock:
/// see [`microsim_stm32::gate`].
pub fn freezes(kind: &str) -> bool {
    let kind = common_kind(kind);
    kind.starts_with("tim")
        || matches!(
            kind,
            "pwm"
                | "usart"
                | "uart"
                | "lpuart"
                | "spi"
                | "i2c"
                | "adc"
                | "comp"
                | "comp3"
                | "lptim"
                | "led"
                | "dma"
        )
}

/// `kind` without the name of the chip whose variant it is.
fn common_kind(kind: &str) -> &str {
    let suffixes = [
        "_f002a", "_f002b", "_f002b_c", "_f021", "_f031", "_f032", "_f040", "_f040_e", "_f07x_e",
        "_l020", "_l090",
    ];
    suffixes.iter().find_map(|suffix| kind.strip_suffix(suffix)).unwrap_or(kind)
}

#[derive(Clone)]
pub struct Pwr {
    traits: Traits,
    base: u32,
    names: Names,
    gate: Gate,
    cr1: u32,
    pvd: Pvd,
    /// PWR_SR's MR_RDY and LPRUN2RUN_RDY, which only the PY32F032 has.
    mr_ready: Flag,
    run_ready: Flag,
    /// The chip has low-power run mode.
    has_low_power_run: bool,
    /// The last reset was one that low-power run mode does not support.
    reset_in_low_power_run: bool,
    /// The HSI's start-up time.
    hsi_start_up: Time,
    /// The last cycle without HCLK, while the chip wakes from Stop mode.
    starts: Option<u64>,
}

/// Add PWR.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F030, description, chip, cx);
}

/// Add the PY32F040's PWR.
pub fn f040_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F040, description, chip, cx);
}

/// Add the PY32F021's PWR.
pub fn f021_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F021, description, chip, cx);
}

/// Add the PY32F031's PWR.
pub fn f031_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F031, description, chip, cx);
}

/// Add the PY32F032's PWR.
pub fn f032_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F032, description, chip, cx);
}

/// Add the PY32F002B's PWR, with the registers that [`crate::f002b`] takes
/// away.
pub(crate) fn f002b_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F002B, description, chip, cx);
}

/// Add the PY32F002B-C's PWR, with the registers that [`crate::f002b`] takes
/// away.
pub(crate) fn f002b_c_add(
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    add_with(F002B_C, description, chip, cx);
}

/// Add the PY32L020's PWR, with the registers that [`crate::f002b`] takes away.
pub(crate) fn l020_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(L020, description, chip, cx);
}

fn add_with(
    traits: Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let pwr = Pwr {
        traits,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        cr1: traits.reset,
        pvd: Pvd::new(CR2_RESET, traits.f032, cx),
        mr_ready: Flag::set(),
        run_ready: Flag::default(),
        has_low_power_run: traits.f032 && !chip.name.ends_with("-B"),
        reset_in_low_power_run: false,
        hsi_start_up: cx.hsi.start_up,
        starts: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(pwr, behaviour));
}

/// Tell the other peripherals what a reset left, and catch up when a register
/// or the detector's input changes, or something is due.
async fn behaviour(cx: Cx<Pwr>) {
    cx.access(|pwr, bus| {
        if pwr.reset_in_low_power_run {
            bus.fault(PeripheralFault::Unmodelled {
                what: "a reset by software, the window watchdog or the option bytes in low-power \
                       run mode",
            });
        }
        pwr.publish(bus);
        pwr.pvd.publish(bus);
    });
    loop {
        let (wake, input) = cx.access(|pwr, bus| {
            let due = pwr.pvd.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            });
            let flag = pwr.low_power_follow(bus);
            (pwr.start(bus).into_iter().chain(due).chain(flag).min(), pwr.pvd.input())
        });
        let cycle = wake.map(|cycle| cx.until(cycle));
        let input = input.map(|net| cx.changed(net));
        first([cx.written(), cx.clock_changed()].into_iter().chain(cycle).chain(input)).await;
    }
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Pwr {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("PWR with its clock disabled in RCC_APBENR1");
        }
        if size == Size::Byte {
            return refused("a byte access to a PWR register");
        }
        Ok(())
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.pvd.cr2,
            reg::SR if !self.traits.f032 => {
                if self.pvd.out {
                    PVDO
                } else {
                    0
                }
            }
            reg::F032_SR if self.traits.f032 => {
                let flags = [
                    (self.mr_ready.is_set, MR_RDY),
                    (self.run_ready.is_set, LPRUN2RUN_RDY),
                    (self.pvd.out, F032_PVDO),
                ];
                flags.into_iter().filter(|(is_set, _)| *is_set).map(|(_, bit)| bit).sum()
            }
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.traits.f032 {
            self.f032_cr1_check(value)?;
        }
        if (value ^ self.traits.reset) & !self.traits.bits != 0 {
            return refused("a reserved bit of PWR_CR1");
        }
        if self.traits.bits & BIAS_CR_SEL != 0 && value & BIAS_CR_SEL != 0 {
            return refused("the regulator's bias from PWR_CR1's BIAS_CR (BIAS_CR_SEL)");
        }
        if !self.traits.f032 && (value & SRAM_RETV) >> 16 < self.traits.least_retention {
            return refused("a reserved value of PWR_CR1's SRAM_RETV");
        }
        if value & LPR != 0 && value & DEEP != 0 {
            return refused("a reserved value of PWR_CR1's LPR");
        }
        if self.traits.f032 {
            self.low_power_write(value, cx)?;
        }
        self.cr1 = value;
        self.publish(cx);
        Ok(())
    }

    /// Refuse what the model of the PY32F032 does not have.
    fn f032_cr1_check(&self, value: u32) -> Result<(), PeripheralFault> {
        let has = |field: u32| value & field == field;
        if value & LPMS > LPRUN {
            return refused("a reserved value of PWR_CR1's LPMS");
        }
        if has(VR_MODE) {
            return refused("a reserved value of PWR_CR1's VR_MODE");
        }
        if has(LPR_VSEL) || has(DLPR_VSEL) {
            return refused("a reserved value of PWR_CR1's LPR_VSEL or DLPR_VSEL");
        }
        if (value ^ self.traits.reset) & MR_VSEL != 0 {
            return refused("another voltage of the main regulator (PWR_CR1 MR_VSEL)");
        }
        if has(FLSSLP_CTRL) {
            return refused("the flash that wakes together with the HSI (PWR_CR1 FLSSLP_CTRL)");
        }
        Ok(())
    }

    /// How long the chip takes to wake from Stop mode: table 6-5, and section
    /// 6.6.1 for the times.
    ///
    /// The register sets how long the chip waits, so these are no parameters of
    /// the chip.
    fn wake_up_time(&self, hsi_hz: u64) -> Time {
        let regulator = match (self.cr1 & LPR, self.traits.deep_regulator) {
            (_, Some(deep)) if self.cr1 & DEEP != 0 => deep(hsi_hz),
            (0, _) if !self.traits.f032 => Time::ZERO,
            _ => (self.traits.regulator)(self.cr1),
        };
        let flash = self.traits.flash[((self.cr1 & FLS_SLPTIME) >> 12) as usize];
        let hsi = match self.cr1 & self.traits.hsion_ctrl {
            0 => regulator + self.hsi_start_up,
            _ => regulator.max(self.hsi_start_up),
        };
        let all = hsi + Time::from_us(flash) + (self.traits.wake_up)(hsi_hz);
        all - self.traits.overlap.min(all)
    }

    /// Go into Stop mode.
    fn enter(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let time = (self.cr1 & FLS_SLPTIME) >> 12;
        if time & 1 != 0 && time >= self.traits.without_flash {
            return refused(
                "Stop mode with PWR_CR1's FLS_SLPTIME at a value that rules out the flash after it",
            );
        }
        if self.traits.f032 && self.cr1 & VR_MODE != VR_MODE_DLPR {
            return refused("Stop mode without the deep low-power regulator (PWR_CR1 VR_MODE)");
        }
        if self.is_leaving_low_power_run() {
            return refused("Stop mode before PWR_SR's MR_RDY and LPRUN2RUN_RDY are set");
        }
        if self.pvd.stops(cx) {
            return refused("Stop mode while the voltage detector's filter has PCLK, which stops");
        }
        cx.gate(Pwr::stopped(cx), false);
        for gate in cx.shared::<Shared>().selected.clone() {
            // One that works there is on the LSI or the LSE, which run on.
            let gates = &cx.shared::<Shared>().gates;
            let kernel = gates.kernel(gate).filter(|_| gates.is_on(gate));
            let kernel = kernel.filter(|_| gates.in_stop(gate).works);
            gate::clock_in_stop(gate, kernel, cx);
        }
        gate::oscillators_stop(true, cx);
        Ok(())
    }

    /// Wake from Stop mode, on HSISYS, which RCC selected on the way in.
    fn wake(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        let hsi = shared.hsi.expect("the chip wakes on the HSI");
        let hz = u128::from(shared.clocks.hclk());
        let time = u128::from(self.wake_up_time(self.traits.hsi[hsi]).as_ps());
        let cycles = (time * hz).div_ceil(1_000_000_000_000) as u64;
        cx.core_halt(cycles);
        // A domain runs from the edge after the one that opens it.
        self.starts = Some(cx.cycle + cycles - 1);
        self.cr1 = self.cr1 & !self.traits.clears | self.traits.sets;
    }

    /// HCLK starts again once the chip has woken. The cycle of that, if it is
    /// still to come.
    fn start(&mut self, cx: &mut BusCx) -> Option<u64> {
        let cycle = self.starts?;
        if cx.cycle < cycle {
            return Some(cycle);
        }
        self.starts = None;
        cx.gate(Pwr::stopped(cx), true);
        gate::oscillators_stop(false, cx);
        None
    }

    /// The domain of what Stop mode stops.
    fn stopped(cx: &BusCx) -> DomainId {
        cx.shared::<Shared>().stopped.expect("a chip with a PWR has the domain")
    }

    /// Tell RCC and the RTC whether DBP lets them be written, and the
    /// comparators whether LPR is set. Those that Deep_stop mode matters to
    /// learn whether it is selected.
    fn publish(&self, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        shared.dbp = self.cr1 & DBP != 0;
        shared.low_power_regulator = self.cr1 & LPR != 0;
        shared.deep_stop = self.cr1 & DEEP != 0;
        self.low_power_publish(cx);
    }
}

impl MemoryMapped for Pwr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let value = self.register(offset & !3)? & !mask | value << shift & mask;
        match offset & !3 {
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 => self.pvd.cr2_write(value, cx)?,
            // PWR_SR is read-only.
            _ => {}
        }
        Ok(())
    }
}

impl Registers for Pwr {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        match mode {
            Some(_) => self.enter(cx)?,
            None => self.wake(cx),
        }
        Ok(true)
    }

    /// Section 6.6: "reset by POR". On the PY32F032 a system reset clears them
    /// too: PY32F032 Reference Manual (Chinese) V0.3 sections 6.4.1 and 6.4.2.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        let refused = self.resets_low_power_run(cause);
        if cause == Reset::PowerOn || self.traits.f032 {
            self.clone_from(initial);
        }
        self.reset_in_low_power_run = refused;
        self.starts = None;
        self.pvd.restart();
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.pvd.release(cx);
        self.clone_from(initial);
        Ok(())
    }
}

pub mod l090;
mod low_power_run;

#[cfg(test)]
mod f032_tests;
#[cfg(test)]
mod stop_tests;
#[cfg(test)]
mod tests {
    //! PWR tests against the PY32F030 Reference Manual V1.6 ("RM"), on
    //! [`crate::testing`]'s bench.

    use super::*;
    use crate::testing::{Bench, RCC_APBENR1};

    const PWR: u32 = 0x4000_7000;
    const RCC_BDCR: u32 = 0x4002_105C;
    const BDRST: u32 = 1 << 16;

    fn bench() -> Bench {
        Bench::new(PWR).enable(RCC_APBENR1, 1 << 28)
    }

    /// RM section 6.6: the reset values.
    #[test]
    fn registers_reset_to_the_manuals_values() {
        let mut b = bench();
        let values = [reg::CR1, reg::CR2, reg::SR].map(|offset| b.read(offset));
        assert_eq!(values, [0x0003_0000, 0x0000_0500, 0]);
    }

    /// RM section 8.6.18, RCC_BDCR: "When PWR_CR1.DBP is 1, it is allowed to
    /// write to this register."
    #[test]
    fn dbp_lets_rcc_bdcr_be_written() {
        let mut b = bench();
        let bdcr = |b: &mut Bench, value: u32| {
            b.mcu.write(RCC_BDCR, Size::Word, value).unwrap();
            b.mcu.read(RCC_BDCR, Size::Word).unwrap()
        };
        assert_eq!(bdcr(&mut b, BDRST), 0);
        b.set(reg::CR1, CR1_RESET | DBP);
        assert_eq!(bdcr(&mut b, BDRST), BDRST);
        b.set(reg::CR1, CR1_RESET);
        assert_eq!(bdcr(&mut b, 0), BDRST);
    }

    /// RM section 6.6.1: "reset by POR".
    #[test]
    fn a_system_reset_keeps_the_registers() {
        let mut b = bench();
        b.set(reg::CR1, CR1_RESET | DBP).set(reg::CR2, 0);
        b.system_reset();
        let mut b = b.enable(RCC_APBENR1, 1 << 28);
        assert_eq!((b.read(reg::CR1), b.read(reg::CR2)), (CR1_RESET | DBP, 0));
        b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
        assert_eq!(b.mcu.read(RCC_BDCR, Size::Word), Ok(BDRST));
    }

    /// RM section 6.6: "The peripheral's registers can be accessed through
    /// half-word or word."
    #[test]
    fn registers_take_halfwords_but_not_bytes() {
        let mut b = bench();
        b.mcu.write(PWR + 2, Size::Half, 0b111).unwrap();
        assert_eq!(b.read(reg::CR1), 0x0007_0000);
        let text = b.mcu.write(PWR + 1, Size::Byte, 1).unwrap_err().to_string();
        assert!(text.contains("a byte access to a PWR register"), "{text}");
    }

    /// What the model does not do is refused.
    #[test]
    fn what_is_not_modelled_is_refused() {
        let mut b = bench();
        for (offset, value, what) in [
            (reg::CR1, CR1_RESET | 1 << 5, "a reserved bit of PWR_CR1"),
            (reg::CR1, CR1_RESET | BIAS_CR_SEL, "BIAS_CR_SEL"),
            (reg::CR1, 0b010 << 16, "SRAM_RETV"),
            (reg::CR2, 0b111 << 9, "FLT_TIME"),
            (reg::CR2, 1 << 3, "a reserved bit of PWR_CR2"),
        ] {
            let text = b.refused(offset, value);
            assert!(text.contains(what), "{what}: {text}");
        }
        let text = Bench::new(PWR).unreadable(reg::CR1);
        assert!(text.contains("PWR with its clock disabled"), "{text}");
    }

    /// PY32F040 Reference Manual V0.2 sections 6.6.1 to 6.6.3: the reset
    /// values, and the bits that PWR_CR1 has: HSION_CTRL, LPR, FLS_SLPTIME, VOS
    /// and DBP.
    #[test]
    fn the_py32f040_has_no_bias_mrrdy_time_and_sram_retv() {
        let config = crate::py32f040::Config::new(crate::py32f040::device());
        let mut b = Bench::with(config, PWR).enable(RCC_APBENR1, 1 << 28);
        let values = [reg::CR1, reg::CR2, reg::SR].map(|offset| b.read(offset));
        assert_eq!(values, [0, 0x0000_0500, 0]);
        let bits = 1 << 19 | 1 << 14 | 0b11 << 12 | 0b11 << 9 | 1 << 8;
        assert_eq!(b.set(reg::CR1, bits).read(reg::CR1), bits);
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            assert!(b.refused(reg::CR1, 1 << bit).contains("a reserved bit of PWR_CR1"), "{bit}");
        }
    }

    /// PY32F031 Reference Manual V0.6 sections 6.6.1 to 6.6.3: SRAM_RETV_CTRL,
    /// which is 1 after reset, LPR, FLS_SLPTIME and DBP. Bit 15, LPR's upper
    /// one, is only for reserved values.
    #[test]
    fn the_py32f031_has_no_vos_mrrdy_time_and_hsion_ctrl() {
        let config = crate::py32f031::Config::new(crate::py32f031::device());
        let mut b = Bench::with(config, PWR).enable(RCC_APBENR1, 1 << 28);
        let values = [reg::CR1, reg::CR2, reg::SR].map(|offset| b.read(offset));
        assert_eq!(values, [1 << 18, 0x0000_0500, 0]);
        let bits = 1 << 18 | 1 << 14 | 0b11 << 12 | 1 << 8;
        assert_eq!(b.set(reg::CR1, bits).read(reg::CR1), bits);
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            assert!(b.refused(reg::CR1, 1 << bit).contains("a reserved bit of PWR_CR1"), "{bit}");
        }
    }
}
