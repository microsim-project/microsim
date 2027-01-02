//! Reset and clock control on the STM32U5: RM0456 rev 7 chapter 11, with
//! the limits of DS14216 rev 5, the STM32U545's datasheet.
//!
//! The system clock after reset is the MSIS at 4 MHz (section 11.4.9).
//! RCC_CFGR1's SW asks for another, and SWS shows the one in use, which follows
//! SW once the clock asked for is ready. HCLK is SYSCLK divided by the AHB
//! prescaler, and PCLK1 to PCLK3 are HCLK divided by the APB prescalers. The
//! regulator's voltage range and the flash's wait states limit HCLK: see
//! [`crate::clocks::FlashLimits::U5`].
//!
//! The enable bit of the clock that is SYSCLK, and that of PLL1's source while
//! PLL1 is, stay set as RCC_CR is written without them (sections 11.4.9 and
//! 11.8.1).
//!
//! The MSI has four RC oscillators, each divided by 1 to 4, which makes sixteen
//! ranges (section 11.4.3). MSIS and MSIK each take one: range 4, 4 MHz, until
//! RCC_ICSCR1's MSIRGSEL is set, and then the one that register has. A range
//! may change only while its clock is off or ready. The frequencies that are no
//! whole number of hertz, such as a third of 4 MHz, are rounded, by far less
//! than the oscillators are off.
// TODO: measure on hardware a change of range, for which DS14216 rev 5 table 83
// has three cycles of the new clock. The model changes it at once, and keeps
// the ready flag set.
//!
//! RCC_CR's MSIPLLEN has the LSE calibrate the RC oscillator that MSIPLLSEL's
//! output uses, and so both outputs if they share it. It then runs at a
//! multiple of 32.768 kHz, those of DS14216 rev 5 table 83. The bit stays
//! clear without LSERDY, and is cleared with LSEON (section 11.8.1). The PLLs
//! and the peripherals on MSIK follow the frequency, but an LPTIM that counts
//! MSIK: that is a fault. MSIPLLFAST only matters to the time until the
//! frequency is exact, and MSIBIAS to the consumption, and to the frequency by
//! 0.2 percent at most, which the model leaves out.
// The model has the exact frequency at once. DS14216 rev 5 table 83 has it
// within 1 percent after 0.8 ms at most, which it is from the start.
// TODO: ES0587 rev 6 section 2.2.15: some chips unlock the PLL mode without a
// cause. The model does not.
//!
//! RCC_ICSCR2 trims each of the MSI's oscillators, and RCC_ICSCR3 the HSI16. A
//! step of MSITRIMx or HSITRIM above 0x10, the value after reset, raises the
//! frequency by the step of DS14216 rev 5 tables 82 and 83, and one below
//! lowers it. All that runs from the clock follows at once, but an LPTIM that
//! counts it: that is a fault. So is trimming the MSI in its PLL mode, as that
//! "must not be used in conjunction with software calibration" (section
//! 11.8.3).
// TODO: measure on hardware that a higher trim is a higher frequency, which
// RM0456 does not say, and that all steps are alike, which the datasheet does
// not.
//!
//! A clock may not be switched off while it is the system clock or is asked for
//! as one: "When a clock source is used directly or through the PLL as a system
//! clock, it is not possible to stop it" (section 11.4.9). Ready flags drop six
//! cycles after their clock is switched off (section 11.8.1).
//!
//! The HSE runs from a crystal of 4 to 50 MHz between OSC_IN and OSC_OUT, or
//! with HSEBYP from a clock on OSC_IN. Without one, HSEON is a fault. HSEBYP
//! and HSEEXT stay as they are over every reset but a power-on reset (section
//! 11.8.1). In voltage range 4 the HSE runs at up to 25 MHz (table 115). The
//! clock security system, CSSON, watches it: see `css`.
//!
//! The HSI48 and the SHSI run at 48 MHz from HSI48ON and SHSION on (sections
//! 11.4.4 and 11.4.5). The CRS trims the HSI48: see [`crate::crs`]. A chip
//! without the SAES has no SHSI: DS14217 rev 5, of the STM32U535, does not have
//! it, though the manual gives RCC_CR's SHSION for all. Setting it is a fault
//! there.
//!
//! RCC_BDCR switches the LSE, from its crystal or a clock on OSC32_IN, and the
//! LSI, once PWR_DBPR's DBP lets a write through. While DBP is clear, it
//! ignores writes. It and its clocks stay as they are over a reset, but a
//! power-on reset. It also gives the RTC and the TAMP their clock, the LSE or
//! the LSI.
//!
//! PLL1 to PLL3 multiply MSIS, the HSI16 or the HSE, and PLL1's output R may be
//! the system clock. They lock after DS14216 rev 5 table 87's tLOCK. Their
//! limits, by voltage range, are checked while they are on: see
//! [`pll::Pll::check`]. A PLL may only start on a source that is ready, and
//! neither its settings nor its source may change while it is on, but for its
//! fraction, by the steps of section 11.4.6. PLL1's source also clocks PWR's
//! booster, which has to be ready before SYSCLK runs above 55 MHz: see
//! `crate::pwr::u5`.
//!
//! RCC_CIER enables the clock ready interrupts, RCC_CIFR has their flags and
//! RCC_CICR clears them. A flag rises when its clock becomes ready while its
//! enable is set.
//!
//! The enable registers switch the clock gates of the peripherals, from
//! [`Description::gates`], and the reset registers hold peripherals in reset
//! (see [`crate::peripheral_reset`]). The clocks of the SRAMs may not be
//! switched off, nor that of the flash, whose power-down mode has no model.
//! RCC_CFGR2 and RCC_CFGR3 can switch off the clock of a whole bus, but for
//! AHB3, which is RCC's own, while no peripheral on it is enabled. The
//! registers for the clocks in Sleep and Stop mode, the SMENRs, keep their
//! reset values, as the model does not stop a clock there: changing one is a
//! fault. RCC_SRDAMR is kept. Its RTCAPBAMEN lets the RTC wake the chip from
//! Stop mode, and its LPTIMxAMEN the LPTIMs.
// TODO: section 11.4.24 has the software wait two cycles of the bus clock after
// it enables a peripheral's clock, before it accesses the peripheral. The model
// allows it at once. Measure on hardware what an access sooner does.
//!
//! RCC_CCIPR1 to RCC_CCIPR3 select the kernel clocks of peripherals: see
//! [`kernels`]. SysTick's stays the one after reset, HCLK / 8.
//! The selections of peripherals without a model are kept. TIMICSEL gives the
//! timers divided clocks to capture: see [`outputs`].
//!
//! In Stop mode, every oscillator but the LSI and the LSE is off (section
//! 11.6). The chip wakes on MSIS, or on the HSI16 with RCC_CFGR1's STOPWUCK,
//! with the prescalers it had. Range 0 of MSIS and MSIK, 48 MHz, becomes range
//! 1, 24 MHz. MSIK starts too, unless both STOPWUCK and STOPKERWUCK are set,
//! and the HSI16 if either is (sections 11.8.1 and 11.8.6). A peripheral on the
//! HSI16 or MSIK that was idle has its clock again once that is ready: see
//! [`kernels`], which also has the peripherals that work in Stop mode.
// TODO: measure on hardware: whether the wake-up sets the clock ready flags of
// RCC_CIFR whose enables are set (the model does), and MSISRANGE after Stop mode
// from range 0. Section 11.8.2 has "range 2 (24 MHz)", but gives range 2 16 MHz.
//!
//! Standby and Shutdown mode reset RCC, but for the backup domain. RCC_CSR's
//! MSISSRANGE and MSIKSRANGE select the ranges of MSIS and MSIK after Standby,
//! until MSIRGSEL is set. After Shutdown, they are in range 4. Shutdown stops
//! the LSI, and is refused while RCC_BDCR has it on.
//!
//! RCC_CSR has the reset flags, which only a power reset clears, or RMVF. The
//! model has Standby keep them and set none. The
//! reset sources "act on the NRST pin" (section 11.3.2), so each sets PINRSTF
//! too.
// TODO: measure on hardware which flags each reset sets, and Standby keeps.
//!
//! What stands in front of this model has RCC_SECCFGR and RCC_PRIVCFGR, and
//! hides the bits that they and other peripherals make secure or privileged:
//! see `crate::trustzone::aware`. The ready flags of secure oscillators request
//! RCC_S, and the others RCC (table 118).
//!
//! The clock outputs MCO and LSCO put clocks on pins: see `outputs`.
//!
//! Not modelled, and a fault: SysTick on another clock, setting an enable bit
//! again before its ready flag drops, reserved values, setting reserved bits,
//! BDRST while the LSE runs, and the HSE stopping while the RTC counts it.
// TODO: measure on hardware the wait states of RCC_CFGR1 to RCC_CFGR3 during a
// switch, and of successive accesses to RCC_BDCR and RCC_CSR (sections 11.8.6 to
// 11.8.8, 11.8.49 and 11.8.50). The model inserts none.
//!
//! The factory calibration of the oscillators, such as MSICAL and HSICAL,
//! differs from chip to chip. The model reads it as 0. A write of RCC_ICSCR2
//! puts "the sum" of the factory's values and the trimming in MSICAL, which is
//! the trimming here (section 11.8.2).

use std::task::Waker;

use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::{Rate, Time};
use microsim_core::units::{Frequency, Ratio};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use self::backup::{Backup, LSCOEN, LSEON, LSESYSEN};
use self::css::Failures;
use self::hse::Hse;
use self::kernels::{Ccipr, Kernels, Ready, Source};
use self::pc13::Pc13;
use self::pll::{FRACEN, FROM_HSE, FROM_HSI16, FROM_MSIS, PLLS, Pll, of_pll};
use super::lanes;
use super::lsco::lsco_pin_give;
use crate::gate::{self, Gate};
use crate::hsi::Hsi;
use crate::mco::{self, Output, Traits};
use crate::oscillator::{Oscillator, Requester};
use crate::peripheral_reset::{self, PeripheralResets};
use crate::pwr::u5::booster_check;
use crate::trustzone::aware::secure_ready_flags;
use crate::u5::Line;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, crs, crystal,
    ramcfg,
};

pub mod backup;
pub mod css;
mod hse;
pub mod kernels;
pub mod outputs;
mod pc13;
pub mod pll;

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const ICSCR1: u32 = 0x08;
    pub const ICSCR2: u32 = 0x0C;
    pub const ICSCR3: u32 = 0x10;
    pub const CRRCR: u32 = 0x14;
    pub const CFGR1: u32 = 0x1C;
    pub const CFGR2: u32 = 0x20;
    pub const CFGR3: u32 = 0x24;
    pub const PLL1CFGR: u32 = 0x28;
    pub const PLL2CFGR: u32 = 0x2C;
    pub const PLL3CFGR: u32 = 0x30;
    pub const PLL1DIVR: u32 = 0x34;
    pub const PLL1FRACR: u32 = 0x38;
    pub const PLL2DIVR: u32 = 0x3C;
    pub const PLL2FRACR: u32 = 0x40;
    pub const PLL3DIVR: u32 = 0x44;
    pub const PLL3FRACR: u32 = 0x48;
    pub const CIER: u32 = 0x50;
    pub const CIFR: u32 = 0x54;
    pub const CICR: u32 = 0x58;
    pub const AHB2RSTR1: u32 = 0x64;
    pub const AHB1ENR: u32 = 0x88;
    pub const AHB2ENR1: u32 = 0x8C;
    pub const AHB2ENR2: u32 = 0x90;
    pub const AHB3ENR: u32 = 0x94;
    pub const APB1ENR1: u32 = 0x9C;
    pub const APB1ENR2: u32 = 0xA0;
    pub const APB2ENR: u32 = 0xA4;
    pub const APB3ENR: u32 = 0xA8;
    pub const AHB1SMENR: u32 = 0xB0;
    pub const AHB2SMENR1: u32 = 0xB4;
    pub const AHB2SMENR2: u32 = 0xB8;
    pub const AHB3SMENR: u32 = 0xBC;
    pub const APB1SMENR1: u32 = 0xC4;
    pub const APB1SMENR2: u32 = 0xC8;
    pub const APB2SMENR: u32 = 0xCC;
    pub const APB3SMENR: u32 = 0xD0;
    pub const SRDAMR: u32 = 0xD8;
    pub const CCIPR1: u32 = 0xE0;
    pub const CCIPR2: u32 = 0xE4;
    pub const CCIPR3: u32 = 0xE8;
    pub const BDCR: u32 = 0xF0;
    pub const CSR: u32 = 0xF4;
    pub const SECCFGR: u32 = 0x110;
    pub const PRIVCFGR: u32 = 0x114;
}

// RCC_CR, section 11.8.1.
pub const MSISON: u32 = 1 << 0;
pub const MSIKERON: u32 = 1 << 1;
pub const MSISRDY: u32 = 1 << 2;
pub const MSIPLLEN: u32 = 1 << 3;
pub const MSIKON: u32 = 1 << 4;
pub const MSIKRDY: u32 = 1 << 5;
pub const MSIPLLSEL: u32 = 1 << 6;
pub const MSIPLLFAST: u32 = 1 << 7;
pub const HSION: u32 = 1 << 8;
pub const HSIKERON: u32 = 1 << 9;
pub const HSIRDY: u32 = 1 << 10;
pub const HSI48ON: u32 = 1 << 12;
pub const HSI48RDY: u32 = 1 << 13;
pub const SHSION: u32 = 1 << 14;
pub const SHSIRDY: u32 = 1 << 15;
pub const HSEON: u32 = 1 << 16;
pub const HSERDY: u32 = 1 << 17;
pub const HSEBYP: u32 = 1 << 18;
pub const CSSON: u32 = 1 << 19;
pub const HSEEXT: u32 = 1 << 20;
pub const PLL1ON: u32 = 1 << 24;
pub const PLL1RDY: u32 = 1 << 25;
pub const PLL2ON: u32 = 1 << 26;
pub const PLL2RDY: u32 = 1 << 27;
pub const PLL3ON: u32 = 1 << 28;
pub const PLL3RDY: u32 = 1 << 29;
const PLLS_ON: u32 = PLL1ON | PLL2ON | PLL3ON;
/// The ready flags, which are read-only.
const CR_READY: u32 =
    MSISRDY | MSIKRDY | HSIRDY | HSI48RDY | SHSIRDY | HSERDY | PLL1RDY | PLL2RDY | PLL3RDY;
/// The bits that the model keeps. HSIKERON and MSIKERON matter in Stop mode
/// only.
const CR_KEPT: u32 = MSISON
    | MSIKERON
    | MSIPLLEN
    | MSIKON
    | MSIPLLSEL
    | MSIPLLFAST
    | HSION
    | HSIKERON
    | HSI48ON
    | SHSION
    | HSEON
    | HSEBYP
    | HSEEXT
    | CSSON
    | PLLS_ON;
/// The bits that only a power-on reset clears.
const CR_POWER_ON: u32 = HSEBYP | HSEEXT;
const CR_RESET: u32 = MSISON | MSIKON;

// RCC_ICSCR1, section 11.8.2.
pub const MSISRANGE: u32 = 0b1111 << 28;
pub const MSIKRANGE: u32 = 0b1111 << 24;
pub const MSIRGSEL: u32 = 1 << 23;
const MSIBIAS: u32 = 1 << 22;
const MSICAL: u32 = 0xF_FFFF;
/// Both in range 4.
const ICSCR1_RESET: u32 = 0x4400_0000;

/// MSITRIM0 to MSITRIM3, section 11.8.3, where RCC_ICSCR1 has MSICAL0 to
/// MSICAL3.
const MSITRIM: u32 = 0xF_FFFF;
/// MSITRIM0 to MSITRIM3 after reset, 0x10 each.
const ICSCR2_RESET: u32 = 0x0008_4210;
/// HSITRIM after reset, 0x10 (section 11.8.4).
const ICSCR3_RESET: u32 = 0x0010_0000;
const HSICAL: u32 = 0xFFF;
const HSITRIM: u32 = 0b1_1111 << 16;
/// A trimming of five bits after reset, which leaves the frequency as it is.
const TRIM_RESET: u32 = 0x10;

// RCC_CFGR1, section 11.8.6.
pub const SW: u32 = 0b11;
pub const SWS: u32 = 0b11 << 2;
pub const STOPWUCK: u32 = 1 << 4;
pub const STOPKERWUCK: u32 = 1 << 5;
const STOP_WAKE_UP: u32 = STOPWUCK | STOPKERWUCK;
/// MCOSEL and MCOPRE.
const MCO: u32 = 0b1111 << 24 | 0b111 << 28;

/// SW's and SWS's values.
pub const MSIS: u32 = 0b00;
pub const HSI16: u32 = 0b01;
pub const HSE: u32 = 0b10;
pub const PLL1: u32 = 0b11;

// RCC_CFGR2, section 11.8.7, and RCC_CFGR3, section 11.8.8.
const HPRE: u32 = 0b1111;
const PPRE1: u32 = 0b111 << 4;
const PPRE2: u32 = 0b111 << 8;
const PPRE3: u32 = 0b111 << 4;
/// DPRE of the DSI, which "must be kept at reset value" on a chip without it.
/// Section 11.8.7 has the reset values: 0 on the STM32U575 and the smaller
/// ones, and 0x6000 on the STM32U59x and STM32U5Ax.
const DPRE: u32 = 0b111 << 12;
const DPRE_RESET: u32 = 0x6000;

/// The most that HCLK may change by at once in voltage range 1, on the
/// STM32U59x and STM32U5Ax, and how long it has to stay in between: section
/// 10.5.4, "the maximum system frequency increase or decrease in the VOS range
/// 1 is 80 MHz".
const MOST_STEP_HZ: u64 = 80_000_000;
const STEP_WAIT: Time = Time::from_us(5);
/// A bit of RCC_CFGR2 or RCC_CFGR3, `register`, that switches off a bus.
struct BusDisable {
    register: u32,
    bit: u32,
    /// An enable register of the bus, and the enables there that the bit leaves
    /// alone.
    enables: u32,
    kept: u32,
}

const fn bus(register: u32, bit: u32, enables: u32, kept: u32) -> BusDisable {
    BusDisable { register, bit, enables, kept }
}

/// AHB1DIS, AHB2DIS1, AHB2DIS2, APB1DIS and APB2DIS in RCC_CFGR2, and APB3DIS
/// in RCC_CFGR3.
const BUSES_DIS: [BusDisable; 7] = [
    // FLASHEN, BKPSRAMEN, DCACHE1EN and SRAM1EN, and the reserved DCACHE2EN.
    bus(reg::CFGR2, 1 << 16, reg::AHB1ENR, 1 << 8 | 0b1101 << 28 | DCACHE2EN),
    // SRAM2EN and SRAM3EN.
    bus(reg::CFGR2, 1 << 17, reg::AHB2ENR1, 0b11 << 30),
    // SRAM5EN, of which section 11.8.7 says nothing. AHB2DIS2 stops "all the
    // AHB2 peripherals clocks", and the memories keep theirs on the others.
    bus(reg::CFGR2, 1 << 18, reg::AHB2ENR2, SRAM5EN),
    bus(reg::CFGR2, 1 << 19, reg::APB1ENR1, 0),
    bus(reg::CFGR2, 1 << 19, reg::APB1ENR2, 0),
    bus(reg::CFGR2, 1 << 20, reg::APB2ENR, 0),
    bus(reg::CFGR3, 1 << 17, reg::APB3ENR, 0),
];
const CFGR2_DIS: u32 = 0b1_1111 << 16;
const AHB3DIS: u32 = 1 << 16;
const APB3DIS: u32 = 1 << 17;

// RCC_CIER, RCC_CIFR and RCC_CICR, sections 11.8.18 to 11.8.20.
pub const LSIRDYF: u32 = 1 << 0;
pub const LSERDYF: u32 = 1 << 1;
pub const MSISRDYF: u32 = 1 << 2;
pub const HSIRDYF: u32 = 1 << 3;
pub const HSERDYF: u32 = 1 << 4;
pub const HSI48RDYF: u32 = 1 << 5;
pub const PLL1RDYF: u32 = 1 << 6;
pub const PLL2RDYF: u32 = 1 << 7;
pub const PLL3RDYF: u32 = 1 << 8;
pub const MSIKRDYF: u32 = 1 << 11;
pub const SHSIRDYF: u32 = 1 << 12;
const READY_FLAGS: u32 = 0b1_1001_1111_1111;
/// CSSF, and CSSC, which clears it.
pub const CSSF: u32 = 1 << 10;
/// The clock ready flags that the model sets.
const FLAGS: [u32; 11] = [
    LSIRDYF, LSERDYF, MSISRDYF, HSIRDYF, HSERDYF, HSI48RDYF, PLL1RDYF, PLL2RDYF, PLL3RDYF,
    MSIKRDYF, SHSIRDYF,
];

/// A clock enable bit that is not a peripheral's gate.
struct MemoryClock {
    offset: u32,
    bit: u32,
}

/// The clocks of the memories, which run after reset: BKPSRAMEN and SRAM1EN,
/// SRAM2EN and SRAM3EN, SRAM5EN, and SRAM4EN (sections 11.8.29 to 11.8.32), and
/// [`DCACHE2EN`]. And that of a PHY, [`OTGHSPHYEN`], which does not.
const MEMORY_CLOCKS: [MemoryClock; 8] = [
    MemoryClock { offset: reg::AHB1ENR, bit: DCACHE2EN },
    MemoryClock { offset: reg::AHB1ENR, bit: BKPSRAMEN },
    MemoryClock { offset: reg::AHB1ENR, bit: 1 << 31 },
    MemoryClock { offset: reg::AHB2ENR1, bit: 1 << 30 },
    MemoryClock { offset: reg::AHB2ENR1, bit: SRAM3EN },
    MemoryClock { offset: reg::AHB2ENR1, bit: OTGHSPHYEN },
    MemoryClock { offset: reg::AHB2ENR2, bit: SRAM5EN },
    MemoryClock { offset: reg::AHB3ENR, bit: 1 << 31 },
];

/// The clocks of SRAM3 and SRAM5, on a chip that has them.
const SRAM3EN: u32 = 1 << 31;
const SRAM5EN: u32 = 1 << 31;
/// OTGHSPHYEN of RCC_AHB2ENR1, the clock of the OTG_HS's PHY, which is off
/// after a reset (section 11.8.30).
const OTGHSPHYEN: u32 = 1 << 15;
/// The clock of DCACHE2, which the STM32U59x and STM32U5Ax have in their reset
/// value of RCC_AHB1ENR: "If not present, consider this bit as reserved and
/// keep at reset value" (section 11.8.29).
const DCACHE2EN: u32 = 1 << 21;
/// The clock of the backup SRAM, which alone of the memories' may stop.
const BKPSRAMEN: u32 = 1 << 28;
/// FLASHEN, which "can be disabled only when the flash memory is in power-down
/// mode" (section 11.8.29).
const FLASHEN: u32 = 1 << 8;

/// The registers that keep their values from reset, with what changing one
/// asks for.
const FIXED: [(u32, u32, &str); 9] = [
    (reg::AHB1SMENR, u32::MAX, SLEEP_CLOCKS),
    (reg::AHB2SMENR1, u32::MAX, SLEEP_CLOCKS),
    (reg::AHB2SMENR2, u32::MAX, SLEEP_CLOCKS),
    (reg::AHB3SMENR, u32::MAX, SLEEP_CLOCKS),
    (reg::APB1SMENR1, u32::MAX, SLEEP_CLOCKS),
    (reg::APB1SMENR2, u32::MAX, SLEEP_CLOCKS),
    (reg::APB2SMENR, u32::MAX, SLEEP_CLOCKS),
    (reg::APB3SMENR, u32::MAX, SLEEP_CLOCKS),
    // Read-only: its HSI48CAL reads as 0.
    (reg::CRRCR, 0, "setting a reserved bit in RCC_CRRCR"),
];

const SLEEP_CLOCKS: &str =
    "a change of a peripheral's clock in Sleep and Stop mode (an RCC SMENR register)";

/// The bits of RCC_CCIPR1 to RCC_CCIPR3 that every chip has (sections 11.8.46
/// to 11.8.48).
const CCIPR: [(u32, u32); 3] =
    [(reg::CCIPR1, 0xEFFF_FFF3), (reg::CCIPR2, 0x0030_78E7), (reg::CCIPR3, 0x0007_FFDF)];
/// The fields that a chip has with the peripheral: its place in [`CCIPR`] and
/// the field.
const OPTIONAL_CCIPR: [(&str, usize, u32); 8] = [
    ("USART2", 0, 0b11 << 2),
    ("SAI2", 1, 0b111 << 8),
    ("USART6", 1, 0b11 << 16),
    ("HSPI1", 1, 0b11 << 22),
    ("LTDC", 1, 1 << 18),
    ("I2C5", 1, 0b11 << 24),
    ("I2C6", 1, 0b11 << 26),
    ("OTG_HS", 1, outputs::OTGHSSEL),
];
/// An output of a PLL, with the index of that, its enable bit and what it
/// divides the source by.
type KernelOutput = (Source, usize, u32, fn(Pll) -> u64);
/// Those that clock peripherals behind a gate.
const KERNEL_OUTPUTS: [KernelOutput; 8] = [
    (Source::Pll1P, 0, pll::PEN, Pll::p),
    (Source::Pll1Q, 0, pll::QEN, Pll::q),
    (Source::Pll2Q, 1, pll::QEN, Pll::q),
    (Source::Pll2P, 1, pll::PEN, Pll::p),
    (Source::Pll2R, 1, pll::REN, Pll::r),
    (Source::Pll3P, 2, pll::PEN, Pll::p),
    (Source::Pll3Q, 2, pll::QEN, Pll::q),
    (Source::Pll3R, 2, pll::REN, Pll::r),
];
/// SYSTICKSEL in RCC_CCIPR1.
const SYSTICKSEL: u32 = 0b11 << 22;

/// The bits of RCC_SRDAMR, section 11.8.45.
const SRDAMR: u32 = 0xBE30_F8E0;

// RCC_CSR, section 11.8.50.
const MSIKSRANGE: u32 = 0b1111 << 8;
const MSISSRANGE: u32 = 0b1111 << 12;
pub const RMVF: u32 = 1 << 23;
const OBLRSTF: u32 = 1 << 25;
const PINRSTF: u32 = 1 << 26;
const BORRSTF: u32 = 1 << 27;
const SFTRSTF: u32 = 1 << 28;
const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;
const RESET_FLAGS: u32 = 0b111_1111 << 25;
/// Both ranges after Standby mode at 4.
const CSR_RESET: u32 = 0x4400;

/// The registers the model implements, but the enable and reset registers of
/// the peripherals, which are the gates'.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(CR_RESET | MSISRDY | MSIKRDY) },
    ModelledRegister { name: "ICSCR1", offset: reg::ICSCR1, reset: Some(ICSCR1_RESET) },
    ModelledRegister { name: "ICSCR2", offset: reg::ICSCR2, reset: Some(ICSCR2_RESET) },
    ModelledRegister { name: "ICSCR3", offset: reg::ICSCR3, reset: Some(ICSCR3_RESET) },
    ModelledRegister { name: "CRRCR", offset: reg::CRRCR, reset: Some(0) },
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: None },
    ModelledRegister { name: "CFGR3", offset: reg::CFGR3, reset: Some(0) },
    ModelledRegister { name: "PLL1CFGR", offset: reg::PLL1CFGR, reset: Some(0) },
    ModelledRegister { name: "PLL1DIVR", offset: reg::PLL1DIVR, reset: Some(pll::DIVR_RESET) },
    ModelledRegister { name: "PLL1FRACR", offset: reg::PLL1FRACR, reset: Some(0) },
    ModelledRegister { name: "PLL2CFGR", offset: reg::PLL2CFGR, reset: Some(0) },
    ModelledRegister { name: "PLL2DIVR", offset: reg::PLL2DIVR, reset: Some(pll::DIVR_RESET) },
    ModelledRegister { name: "PLL2FRACR", offset: reg::PLL2FRACR, reset: Some(0) },
    ModelledRegister { name: "PLL3CFGR", offset: reg::PLL3CFGR, reset: Some(0) },
    ModelledRegister { name: "PLL3DIVR", offset: reg::PLL3DIVR, reset: Some(pll::DIVR_RESET) },
    ModelledRegister { name: "PLL3FRACR", offset: reg::PLL3FRACR, reset: Some(0) },
    ModelledRegister { name: "CIER", offset: reg::CIER, reset: Some(0) },
    ModelledRegister { name: "CIFR", offset: reg::CIFR, reset: Some(0) },
    ModelledRegister { name: "CICR", offset: reg::CICR, reset: Some(0) },
    // The enable registers with clocks of memories, besides the gates.
    ModelledRegister { name: "AHB1ENR", offset: reg::AHB1ENR, reset: None },
    ModelledRegister { name: "AHB2ENR1", offset: reg::AHB2ENR1, reset: None },
    ModelledRegister { name: "AHB2ENR2", offset: reg::AHB2ENR2, reset: None },
    ModelledRegister { name: "AHB3ENR", offset: reg::AHB3ENR, reset: Some(0x8000_0000) },
    ModelledRegister { name: "SRDAMR", offset: reg::SRDAMR, reset: Some(0) },
    ModelledRegister { name: "CCIPR1", offset: reg::CCIPR1, reset: Some(0) },
    ModelledRegister { name: "CCIPR2", offset: reg::CCIPR2, reset: Some(0) },
    ModelledRegister { name: "CCIPR3", offset: reg::CCIPR3, reset: Some(0) },
    ModelledRegister { name: "BDCR", offset: reg::BDCR, reset: Some(0) },
    ModelledRegister { name: "CSR", offset: reg::CSR, reset: Some(POWER_ON_FLAGS | CSR_RESET) },
    ModelledRegister { name: "SECCFGR", offset: reg::SECCFGR, reset: Some(0) },
    ModelledRegister { name: "PRIVCFGR", offset: reg::PRIVCFGR, reset: Some(0) },
];

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

const RESERVED: &str = "setting a reserved bit in an RCC register";

/// The AHB prescaler's division factor.
fn hpre(cfgr2: u32) -> u64 {
    match cfgr2 & HPRE {
        0..=7 => 1,
        n @ 8..=11 => 1 << (n - 7),
        n => 1 << (n - 6),
    }
}

/// The division factor of the APB prescaler `field` of `register`.
fn ppre(register: u32, field: u32) -> u64 {
    match (register & field) >> field.trailing_zeros() {
        0..=3 => 1,
        n => 1 << (n - 3),
    }
}

/// The reset flags that a power-on reset sets.
const POWER_ON_FLAGS: u32 = BORRSTF | PINRSTF;

/// The reset flags that a reset after `cause` sets.
fn flags(cause: Reset) -> u32 {
    match cause {
        Reset::PowerOn | Reset::Shutdown => POWER_ON_FLAGS,
        Reset::External => PINRSTF,
        Reset::Software => SFTRSTF | PINRSTF,
        Reset::Watchdog => IWDGRSTF | PINRSTF,
        Reset::WindowWatchdog => WWDGRSTF | PINRSTF,
        Reset::OptionBytes => OBLRSTF | PINRSTF,
        // No peripheral of the U5 asks for another, and a brown-out is a
        // power-on reset there.
        _ => 0,
    }
}

/// The steps by which `trim`, the value of a field of five bits, is off its
/// value after reset.
fn trim_steps(trim: u32) -> i64 {
    i64::from(trim & 0b1_1111) - i64::from(TRIM_RESET)
}

/// `hz` after `steps` of the trimming, each `step` of it.
fn trimmed(hz: u64, steps: i64, step: Ratio) -> u64 {
    let ppm = steps * step.as_ppm().cast_signed();
    let scaled = hz * 1_000_000u64.saturating_add_signed(ppm);
    (scaled + 500_000) / 1_000_000
}

/// The MSI's four RC oscillators, MSIRC0 to MSIRC3, on one chip.
#[derive(Clone, Copy, Debug)]
struct Msi {
    rates: [Rate; 4],
    /// The step of the trimming.
    step: Ratio,
}

impl Msi {
    /// Section 11.4.3 has the third at 3.072 MHz, and DS14216 rev 5 table 83 at
    /// 3.05 to 3.12 MHz. The nominal frequency is the manual's.
    fn of(cx: &Context) -> Msi {
        let rate = |symbol, nominal_hz| Rate { hz: cx.frequency(symbol).as_hz(), nominal_hz };
        let rates = [
            rate("fMSI(0)", 48_000_000),
            rate("fMSI", 4_000_000),
            rate("fMSI(8)", 3_072_000),
            rate("fMSI(12)", 400_000),
        ];
        Msi { rates, step: cx.ratio("TRIM(MSI)") }
    }

    /// The oscillators as `tree` has them, trimmed or in PLL mode.
    ///
    /// DS14216 rev 5 table 83 has the frequencies in PLL mode, rounded, with
    /// the LSE at 32.768 kHz.
    fn in_mode(mut self, tree: Tree) -> Msi {
        const FACTORS: [u64; 4] = [1465, 122, 94, 12];
        for (rate, shift) in self.rates.iter_mut().zip([15, 10, 5, 0]) {
            rate.hz = trimmed(rate.hz, trim_steps(tree.icscr2 >> shift), self.step);
        }
        if tree.cr & MSIPLLEN != 0 {
            let output = usize::from(tree.cr & MSIPLLSEL == 0);
            let index = tree.msi_ranges()[output] as usize / 4;
            self.rates[index].hz = FACTORS[index] * crystal::LSE_HZ;
        }
        self
    }

    /// The frequencies of MSIS and MSIK, before and over their dividers.
    fn rates(self, tree: Tree) -> [(Rate, u64); 2] {
        let msi = self.in_mode(tree);
        tree.msi_ranges().map(|range| msi.range(range))
    }

    /// The oscillator of `range`, and what it is divided by (section 11.4.3).
    fn range(self, range: u32) -> (Rate, u64) {
        (self.rates[range as usize / 4], u64::from(range % 4) + 1)
    }

    /// MSIS or MSIK in `range`, off.
    ///
    /// DS14216 rev 5 table 83, note 5 of which has the time from switching it
    /// on to its ready flag: 13 cycles of MSIRC0, or 4 of another oscillator,
    /// and 11 of the clock.
    fn oscillator(self, range: u32) -> Oscillator {
        let (Rate { hz, .. }, divider) = self.range(range);
        let cycles = if range < 4 { 13 } else { 4 } + 11 * divider;
        let start_up = Time::from_ps(cycles * 1_000_000_000_000 / hz);
        Oscillator::new(hz / divider, start_up, STOP_CYCLES)
    }

    /// MSIS or MSIK in `range`, which has been ready since `since`.
    fn running(self, range: u32, since: Time) -> Oscillator {
        let (Rate { hz, .. }, divider) = self.range(range);
        let mut oscillator = Oscillator::new(hz / divider, Time::ZERO, STOP_CYCLES);
        oscillator.request(Requester::Rcc, true, since);
        oscillator
    }
}

/// An oscillator that has only its on bit and its ready flag, off, with the
/// frequency and the start-up time of its description, and the cycles for which
/// its ready flag stays set after it stops.
fn fixed_oscillator(cx: &Context, [hz, start_up]: [&str; 2], stop_cycles: u64) -> Oscillator {
    Oscillator::new(cx.frequency(hz).as_hz(), cx.time(start_up), stop_cycles)
}

/// A PLL, off, which locks after `lock`.
///
/// The model uses only the time it is ready at. Its frequency is that of what
/// it multiplies.
// TODO: measure on hardware when PLLxRDY drops after PLLxON is cleared. The
// manual does not say. The model drops it at once.
fn pll_off(lock: Time) -> Oscillator {
    Oscillator::new(4_000_000, lock, 0)
}

const TRIMMED_PLL_MODE: &str = "the MSI's PLL mode (RCC_CR MSIPLLEN) with its trimming (RCC_ICSCR2), \
                                which RM0456 rev 7 section 11.8.3 rules out";

const MSIK_USED: &str = "switching MSIK off or changing its range while a peripheral runs from it";

/// The refusal of a change of the settings of the PLL with the index `index`
/// while it is on.
fn pll_runs(index: usize) -> Result<(), PeripheralFault> {
    refused(of_pll!(
        index,
        "a change of ",
        "'s settings while it is on (RM0456 rev 7 section 11.4.6)"
    ))
}

/// The cycles for which a ready flag stays set after its clock is switched off
/// (section 11.8.1).
const STOP_CYCLES: u64 = 6;

/// What RTCCLK is of the HSE. RM0456 rev 7 section 11.4.14.
const RTC_HSE_DIVIDER: u64 = 32;

/// A clock enable register and the gates behind its bits.
struct Enable {
    offset: u32,
    value: u32,
    /// The value after reset.
    reset: u32,
    /// The bits of the memories' clocks, which have no gate.
    memories: u32,
    /// Some bits have several gates.
    gates: Vec<(u32, Gate)>,
}

/// The registers that choose the system clock and its frequency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Tree {
    /// RCC_CR but its ready flags.
    cr: u32,
    icscr1: u32,
    icscr2: u32,
    /// Whether RCC_ICSCR2 was written since the reset.
    is_msi_trimmed: bool,
    icscr3: u32,
    cfgr2: u32,
    cfgr3: u32,
    plls: [Pll; 3],
    /// The ranges of MSIS and MSIK until MSIRGSEL is set. Those of RCC_CSR
    /// count from the next Standby mode on.
    first_ranges: [u32; 2],
    /// The system clock in use, as SWS shows it.
    sws: u32,
}

impl Tree {
    const RESET: Tree = Tree {
        cr: CR_RESET,
        icscr1: ICSCR1_RESET,
        icscr2: ICSCR2_RESET,
        is_msi_trimmed: false,
        icscr3: ICSCR3_RESET,
        cfgr2: 0,
        cfgr3: 0,
        plls: [Pll::RESET; 3],
        first_ranges: [4; 2],
        sws: MSIS,
    };

    /// The ranges of MSIS and MSIK.
    fn msi_ranges(self) -> [u32; 2] {
        match self.icscr1 & MSIRGSEL {
            0 => self.first_ranges,
            _ => [self.icscr1 >> 28, self.icscr1 >> 24 & 0b1111],
        }
    }

    /// The bits of the enable register at `offset` that enable nothing, as
    /// RCC_CFGR2 or RCC_CFGR3 has the clock of their bus off.
    fn stopped_enables(self, offset: u32) -> u32 {
        let is_off = |bus: &&BusDisable| {
            let value = if bus.register == reg::CFGR2 { self.cfgr2 } else { self.cfgr3 };
            bus.enables == offset && value & bus.bit != 0
        };
        BUSES_DIS.iter().find(is_off).map_or(0, |bus| !bus.kept)
    }

    /// The division factors of the APB prescalers.
    fn apb_dividers(self) -> [u64; 3] {
        [ppre(self.cfgr2, PPRE1), ppre(self.cfgr2, PPRE2), ppre(self.cfgr3, PPRE3)]
    }
}

/// Add the U5's RCC.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let rcc = Rcc::new(description, chip, cx);
    rcc.counted_publish(&mut cx.shared);
    let input = chip.lse_pins.as_ref().map(|[input, _]| input);
    cx.shared.lse_input = cx.clock_pin(chip, input);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, rcc);
}

/// RCC's registers and oscillators.
pub struct Rcc {
    base: u32,
    names: Names,
    msi: Msi,
    hsi: Hsi,
    /// The step of the HSI16's trimming.
    hsi_step: Frequency,
    tree: Tree,
    /// RCC_CFGR1's SW: the system clock asked for.
    sw: u32,
    /// The address and the size of the backup SRAM.
    backup_sram: Option<(u32, u32)>,
    /// RCC_CFGR1's STOPWUCK and STOPKERWUCK.
    stop_wake_up: u32,
    /// RCC_CFGR1's MCOSEL and MCOPRE.
    mco: u32,
    mco_output: Output,
    /// The clock gates of the RNG, of the USB or the OTG_FS, and of the SAES.
    rng_gate: Gate,
    usb_gate: Gate,
    saes_gate: Gate,
    /// OTGHSPHYEN of RCC_AHB2ENR1.
    has_phy_clock: bool,
    /// The output LSCO, from when RCC is first polled.
    lsco_output: Option<Output>,
    /// The clocks of [`outputs::PERIPHERAL_CLOCKS`].
    peripheral_clocks: [Output; outputs::PERIPHERAL_CLOCKS.len()],
    msis: Oscillator,
    msik: Oscillator,
    hsi16: Oscillator,
    hsi48: Oscillator,
    /// The HSI48's frequency without trimming, its start-up time and the step
    /// of its trimming.
    hsi48_built: (u64, Time, Ratio),
    /// TRIM of CRS_CR as the HSI48 has it.
    hsi48_trim: u32,
    /// Only a chip with the SAES has it.
    shsi: Option<Oscillator>,
    hse: Hse,
    plls: [Oscillator; 3],
    /// tLOCK in integer and in fractional mode.
    locks: [Time; 2],
    /// When each PLL's PLLxFRACEN was last cleared.
    fracen_cleared: [Time; 3],
    backup: Backup,
    pc13: Pc13,
    /// The chip has the erratum of the clocks in Stop 2 and Stop 3 mode.
    may_hang: bool,
    /// The OTG_FS's reset is in two halves, of which the DCMI's has one: see
    /// [`Rcc::otg_reset_check`].
    halves_otg_reset: bool,
    /// The chip is an STM32U595 or STM32U5A5.
    is_u595: bool,
    /// What HCLK had before its last steps, and until when.
    left: Vec<(Time, u64)>,
    cier: u32,
    cifr: u32,
    /// When each enable of RCC_CIER was last set, in the order of [`FLAGS`].
    enabled_at: [Time; FLAGS.len()],
    /// The time each clock was last ready at that set its flag, so that
    /// clearing the flag does not set it again.
    flagged: [Option<Time>; FLAGS.len()],
    /// The cycle RCC waits for to set the next flag, if it waits.
    flag_wait: Option<u64>,
    enables: Vec<Enable>,
    resets: PeripheralResets,
    /// RCC_CCIPR1 to RCC_CCIPR3.
    ccipr: Ccipr,
    /// The bits that they have.
    ccipr_bits: [u32; 3],
    srdamr: u32,
    /// The peripherals whose kernel clocks these select.
    kernels: Kernels,
    csr: u32,
    /// Where CSSF and LSECSSD go.
    failures: Failures,
    /// In Stop mode.
    is_stopped: bool,
    /// The flags of RCC_CIFR that are secure.
    secure_flags: u32,
    /// The interrupt lines RCC and RCC_S.
    irqs: [u32; 2],
    waker: Option<Waker>,
}

/// The registers that enable the clocks of the peripherals, as after a reset.
fn enables(chip: &Description, cx: &mut Context) -> Vec<Enable> {
    let mut enables: Vec<Enable> = vec![];
    for gate in &chip.gates {
        let bit = (1 << gate.bit, cx.gate(&gate.peripheral));
        let reset = if gate.reset { bit.0 } else { 0 };
        match enables.iter_mut().find(|enable| enable.offset == gate.register) {
            Some(enable) => {
                enable.gates.push(bit);
                enable.reset |= reset;
            }
            None => {
                let offset = gate.register;
                let memories = MEMORY_CLOCKS.iter().filter(|clock| clock.offset == offset);
                let memories = memories.filter(|clock| match (clock.offset, clock.bit) {
                    (reg::AHB2ENR1, SRAM3EN) => chip.sram3.is_some(),
                    (reg::AHB2ENR1, OTGHSPHYEN) => chip.peripheral("OTG_HS").is_some(),
                    (reg::AHB2ENR2, SRAM5EN) => chip.sram5.is_some(),
                    (reg::AHB1ENR, DCACHE2EN) => {
                        Line::of(chip) == Line::U595 && chip.peripheral("DCACHE2").is_none()
                    }
                    _ => true,
                });
                let memories = memories.fold(0, |bits, clock| bits | clock.bit);
                let reset = reset | memories & !OTGHSPHYEN;
                enables.push(Enable { offset, value: 0, reset, memories, gates: vec![bit] });
            }
        }
    }
    enables
}

impl Rcc {
    /// RCC as after power-on.
    fn new(description: &PeripheralDescription, chip: &Description, cx: &mut Context) -> Rcc {
        let msi = Msi::of(cx);
        // DS14216 rev 5 tables 84 and 85.
        // TODO: measure on hardware when HSI48RDY drops after HSI48ON is
        // cleared. Section 11.8.1 has six cycles for the others. The model
        // drops it at once.
        let hsi48 = (cx.frequency("fHSI48").as_hz(), cx.time("tsu(HSI48)"));
        let hsi48_built = (hsi48.0, hsi48.1, cx.ratio("TRIM(HSI48)"));
        let mut rcc = Rcc {
            base: description.base,
            names: Names::new(description),
            msi,
            hsi: cx.hsi,
            hsi_step: cx.frequency("TRIM(HSI16)"),
            tree: Tree::RESET,
            sw: MSIS,
            stop_wake_up: 0,
            mco: 0,
            rng_gate: cx.gate("RNG"),
            usb_gate: cx.gate(if chip.peripheral("USB").is_some() { "USB" } else { "OTG_FS" }),
            saes_gate: cx.gate("SAES"),
            has_phy_clock: false,
            mco_output: Output::new(mco::MCO, outputs::MCO_WAIT, Traits::UNMEASURED, cx),
            lsco_output: None,
            peripheral_clocks: outputs::PERIPHERAL_CLOCKS
                .map(|signal| Output::new(signal, 0, outputs::PERIPHERAL_CLOCK, cx)),
            msis: msi.running(4, Time::ZERO),
            msik: msi.running(4, Time::ZERO),
            hsi16: Oscillator::new(cx.hsi.rate.hz, cx.hsi.start_up, STOP_CYCLES),
            hsi48: Oscillator::new(hsi48.0, hsi48.1, 0),
            hsi48_built,
            hsi48_trim: crs::HSI48_TRIM_RESET,
            shsi: chip
                .peripheral("SAES")
                .map(|_| fixed_oscillator(cx, ["fSHSI", "tSU(SHSI)"], STOP_CYCLES)),
            hse: Hse::default(),
            plls: [(); 3].map(|()| pll_off(Time::ZERO)),
            locks: ["tLOCK", "tLOCK(fractional)"].map(|symbol| cx.time(symbol)),
            fracen_cleared: [Time::ZERO; 3],
            backup: Backup::new(chip, cx),
            backup_sram: chip.backup_sram,
            pc13: Pc13::new(chip, cx),
            may_hang: cx.is_revision_of(Line::U585, &["X", "W"]),
            halves_otg_reset: cx.is_revision_of(Line::U585, &["X"]),
            is_u595: cx.shared.u5.line == Line::U595,
            left: Vec::new(),
            cier: 0,
            cifr: 0,
            enabled_at: [Time::ZERO; FLAGS.len()],
            flagged: [None; FLAGS.len()],
            flag_wait: None,
            enables: enables(chip, cx),
            resets: PeripheralResets::with(chip, &peripheral_reset::U5),
            ccipr: [0; 3],
            ccipr_bits: ccipr_bits(chip),
            srdamr: 0,
            kernels: Kernels::new(cx),
            csr: CSR_RESET | flags(Reset::PowerOn),
            failures: Failures::new(cx),
            is_stopped: false,
            secure_flags: 0,
            irqs: [description.interrupts[0], description.interrupts[1]],
            waker: None,
        };
        rcc.reset_enables();
        assert_eq!(rcc.hclk(rcc.tree).nominal_hz, chip.reset_hz, "the chip starts on MSIS");
        rcc
    }

    fn reset_enables(&mut self) {
        for enable in &mut self.enables {
            enable.value = enable.reset;
        }
        self.has_phy_clock = false;
    }

    /// The HSI16's rate, trimmed as `tree` has it.
    fn hsi_rate(&self, tree: Tree) -> Rate {
        let Rate { hz, nominal_hz } = self.hsi.rate;
        let off = trim_steps(tree.icscr3 >> 16) * self.hsi_step.as_hz().cast_signed();
        Rate { hz: hz.saturating_add_signed(off), nominal_hz }
    }

    /// The HSI48, off, trimmed as the CRS has it.
    fn hsi48_off(&self) -> Oscillator {
        let (hz, start_up, step) = self.hsi48_built;
        let steps = i64::from(self.hsi48_trim) - i64::from(crs::HSI48_TRIM_RESET);
        Oscillator::new(trimmed(hz, steps, step), start_up, 0)
    }

    /// Have the HSI48 run as the CRS trims it.
    fn hsi48_follow(&mut self, cx: &mut BusCx) {
        let trim = cx.shared::<Shared>().u5.hsi48_trim;
        if trim == self.hsi48_trim {
            return;
        }
        self.hsi48_trim = trim;
        let ready = self.hsi48.ready_at();
        self.hsi48 = self.hsi48_off();
        if let Some(at) = ready {
            self.hsi48 = Oscillator::new(self.hsi48.hz(), Time::ZERO, 0);
            self.hsi48.request(Requester::Rcc, true, at);
        }
        self.kernels_follow(cx);
    }

    /// The oscillator that `pll` takes its input from in `tree`, and what it is
    /// divided by, if PLLxSRC selects one that the model runs.
    fn pll_source(&self, tree: Tree, pll: Pll) -> Option<(Rate, u64)> {
        match pll.cfgr & pll::SRC {
            FROM_MSIS => Some(self.msi.rates(tree)[0]),
            FROM_HSI16 => Some((self.hsi_rate(tree), 1)),
            FROM_HSE => self.hse.rate().map(|rate| (rate, 1)),
            _ => None,
        }
    }

    /// The clock that PLLxSRC selects for `pll`, if the model runs it.
    fn pll_oscillator(&self, pll: Pll) -> Option<&Oscillator> {
        match pll.cfgr & pll::SRC {
            FROM_MSIS => Some(&self.msis),
            FROM_HSI16 => Some(&self.hsi16),
            FROM_HSE => self.hse.oscillator(),
            _ => None,
        }
    }

    /// SYSCLK's rate, divided by `prescaler`, to a hertz.
    fn sysclk(&self, tree: Tree, prescaler: u64) -> Rate {
        let pll1 = tree.plls[0];
        let source = self.pll_source(tree, pll1);
        let (rate, factor, divider) = match (tree.sws, source, self.hse.rate()) {
            (PLL1, Some((rate, divider)), _) => (rate, pll1.factor(), divider * pll1.r()),
            (HSI16, ..) => (self.hsi_rate(tree), 1, 1),
            (HSE, _, Some(rate)) => (rate, 1, 1),
            _ => {
                let (rate, divider) = self.msi.rates(tree)[0];
                (rate, 1, divider)
            }
        };
        let divider = divider * prescaler;
        rate.derived((rate.nominal_hz * factor + divider / 2) / divider)
    }

    fn hclk(&self, tree: Tree) -> Rate {
        self.sysclk(tree, hpre(tree.cfgr2))
    }

    /// Why the clocks that run rule out each voltage range, from range 1, if
    /// they do.
    ///
    /// Section 11.4.10: in range 4, MSIS and MSIK are "up to 24 MHz range", and
    /// the HSE runs at up to 25 MHz.
    fn ruled_out(&self, tree: Tree) -> [Option<PeripheralFault>; 4] {
        let [msis, msik] = tree.msi_ranges();
        let fast = tree.cr & MSISON != 0 && msis == 0 || tree.cr & MSIKON != 0 && msik == 0;
        let fast_hse =
            tree.cr & HSEON != 0 && self.hse.rate().is_some_and(|hse| hse.hz > hse::RANGE_4_HZ);
        [1, 2, 3, 4].map(|range| {
            if range == 4 && fast {
                let what = "the MSI at 48 MHz in voltage range 4, which allows 24 MHz (RM0456 rev \
                            7 table 115)";
                return Some(PeripheralFault::Unmodelled { what });
            }
            if range == 4 && fast_hse {
                let what = "the HSE above 25 MHz in voltage range 4 (RM0456 rev 7 table 115)";
                return Some(PeripheralFault::Unmodelled { what });
            }
            let on = (0..3).filter(|&index| tree.cr & PLLS[index].on != 0);
            on.filter_map(|index| match self.pll_source(tree, tree.plls[index]) {
                Some((rate, divider)) => {
                    tree.plls[index].check(index, rate.nominal_hz / divider, range).err()
                }
                None => Some(PeripheralFault::Unmodelled {
                    what: of_pll!(index, "", " without a source (RCC_PLLxCFGR PLLxSRC)"),
                }),
            })
            .next()
        })
    }

    /// Whether a PLL or the booster runs from the source that PLLxSRC selects
    /// as `source`.
    fn feeds(&self, source: u32, cx: &BusCx) -> bool {
        let boosts = cx.shared::<Shared>().u5.booster.is_on();
        self.tree.plls.iter().zip(&PLLS).enumerate().any(|(index, (pll, registers))| {
            let is_used = self.tree.cr & registers.on != 0 || index == 0 && boosts;
            is_used && pll.cfgr & pll::SRC == source
        })
    }

    /// Tell PWR of SYSCLK, and of the clock that the booster gets.
    fn publish(&self, cx: &mut BusCx) {
        let sysclk_hz = self.sysclk(self.tree, 1).nominal_hz;
        let pll1 = self.tree.plls[0];
        let source = self.pll_source(self.tree, pll1);
        let ready = self.pll_oscillator(pll1).and_then(Oscillator::ready_at);
        let clock = match (source, ready, pll1.booster_divider()) {
            (Some((rate, divider)), Some(at), Some(by)) => {
                Some((rate.nominal_hz / (divider * by), at))
            }
            _ => None,
        };
        let booster = &mut cx.shared_mut::<Shared>().u5.booster;
        (booster.sysclk_hz, booster.clock) = (sysclk_hz, clock);
        self.rtc_hse_publish(cx);
    }

    /// Tell the RTC of the HSE divided by 32, while RCC_BDCR selects it and it
    /// is on.
    fn rtc_hse_publish(&self, cx: &mut BusCx) {
        let is_on = self.tree.cr & HSEON != 0 && self.backup.has_rtc_on_hse();
        let hse = self.hse.oscillator().filter(|_| is_on);
        if hse.is_some() || cx.shared::<Shared>().hse.is_some() {
            let mut hse = hse.cloned();
            hse.iter_mut().for_each(|hse| hse.divider_set(RTC_HSE_DIVIDER));
            cx.shared_mut::<Shared>().hse = hse;
        }
    }

    /// Refuse to stop the HSE while the RTC or the TAMP counts it.
    fn rtc_hse_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let is_counted = shared.rtc_needs_clock || shared.tamp_needs_clock;
        if is_counted && shared.hse.is_some() {
            return refused("the HSE stopping while the RTC or the TAMP counts it");
        }
        Ok(())
    }

    /// The frequency of an output in `tree` of the PLL with the index `index`,
    /// if `enable` has it on. `divides` is what it divides the source by.
    fn pll_output_hz(
        &self,
        tree: Tree,
        index: usize,
        enable: u32,
        divides: impl Fn(Pll) -> u64,
    ) -> Option<u64> {
        let pll = tree.plls[index];
        let is_on = tree.cr & PLLS[index].on != 0 && pll.cfgr & enable != 0;
        let (rate, divider) = self.pll_source(tree, pll).filter(|_| is_on)?;
        let divider = divider * divides(pll);
        Some((rate.hz * pll.factor() + divider / 2) / divider)
    }

    /// The frequency of PLL2's output R in `tree`, if it is on.
    fn pll2_r_hz(&self, tree: Tree) -> Option<u64> {
        self.pll_output_hz(tree, 1, pll::REN, Pll::r)
    }

    /// Those of [`KERNEL_OUTPUTS`].
    fn pll_kernels_hz(&self, tree: Tree) -> [Option<u64>; KERNEL_OUTPUTS.len()] {
        KERNEL_OUTPUTS
            .map(|(_, index, enable, divides)| self.pll_output_hz(tree, index, enable, divides))
    }

    /// The output of `hz` of the PLL with the index `index`, while that runs.
    fn pll_clock(&self, index: usize, hz: Option<u64>) -> Option<Oscillator> {
        let (hz, ready) = hz.zip(self.plls[index].ready_at())?;
        let mut clock = Oscillator::new(hz, Time::ZERO, 0);
        clock.request(Requester::Rcc, true, ready);
        Some(clock)
    }

    /// The outputs of [`KERNEL_OUTPUTS`], as the peripherals run from them.
    fn pll_kernels(&self) -> Vec<(Source, Oscillator)> {
        let outputs = KERNEL_OUTPUTS.into_iter().zip(self.pll_kernels_hz(self.tree));
        outputs
            .filter_map(|((source, index, ..), hz)| Some((source, self.pll_clock(index, hz)?)))
            .collect()
    }

    /// Tell the LPTIMs, the ADCs and the DAC of the clocks that they count, and
    /// of those selected.
    fn counted_publish(&self, shared: &mut Shared) {
        let counted = &mut shared.u5.counted;
        (counted.hsi16, counted.msik) = (Some(self.hsi16.clone()), Some(self.msik.clone()));
        counted.hse = self.hse.oscillator().cloned();
        let pll2_r = self.pll_clock(1, self.pll2_r_hz(self.tree));
        counted.pll2_r = pll2_r.map(|pll| (pll, self.tree.plls[1].r_divider()));
        counted.ccipr = self.ccipr;
    }

    /// Whether MSIK clocks a peripheral.
    fn is_msik_used(&self, cx: &BusCx) -> bool {
        self.kernels.is_used(Source::Msik, &self.ccipr, cx)
    }

    /// The oscillator that `sw` asks for as the system clock, if it is there.
    fn source(&self, sw: u32) -> Option<&Oscillator> {
        match sw {
            MSIS => Some(&self.msis),
            HSI16 => Some(&self.hsi16),
            HSE => self.hse.oscillator(),
            PLL1 => Some(&self.plls[0]),
            _ => None,
        }
    }

    /// When the clock of RCC_CIFR's flag `flag` is, or was, ready, while it
    /// runs.
    fn ready_at(&self, flag: u32, shared: &Shared) -> Option<Time> {
        match flag {
            LSIRDYF => shared.lsi.ready_at(),
            LSERDYF => self.backup.lse_ready_at(),
            MSISRDYF => self.msis.ready_at(),
            HSIRDYF => self.hsi16.ready_at(),
            HSI48RDYF => self.hsi48.ready_at(),
            SHSIRDYF => self.shsi.as_ref().and_then(Oscillator::ready_at),
            HSERDYF => self.hse.oscillator().and_then(Oscillator::ready_at),
            MSIKRDYF => self.msik.ready_at(),
            _ => {
                let index = PLLS.iter().position(|pll| pll.flag == flag);
                self.plls[index.expect("the other flags are the PLLs'")].ready_at()
            }
        }
    }

    /// The PLL that has a register at `offset`, with its index.
    fn pll_at(&self, offset: u32) -> (usize, Pll) {
        let index = PLLS.iter().position(|pll| [pll.cfgr, pll.divr, pll.fracr].contains(&offset));
        let index = index.expect("RCC_PLL1CFGR to RCC_PLL3FRACR are the PLLs' registers");
        (index, self.tree.plls[index])
    }

    fn register(&self, offset: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR => {
                let now = cx.clock.time_of_edge(cx.cycle);
                let clocks = [
                    (Some(&self.msis), MSISRDY),
                    (Some(&self.msik), MSIKRDY),
                    (Some(&self.hsi16), HSIRDY),
                    (Some(&self.hsi48), HSI48RDY),
                    (self.shsi.as_ref(), SHSIRDY),
                    (self.hse.oscillator(), HSERDY),
                    (Some(&self.plls[0]), PLL1RDY),
                    (Some(&self.plls[1]), PLL2RDY),
                    (Some(&self.plls[2]), PLL3RDY),
                ];
                let ready =
                    clocks.iter().filter(|(clock, _)| clock.is_some_and(|clock| clock.ready(now)));
                self.tree.cr | ready.fold(0, |flags, (_, flag)| flags | flag)
            }
            reg::ICSCR1 if self.tree.is_msi_trimmed => self.tree.icscr1 | self.tree.icscr2,
            reg::ICSCR1 => self.tree.icscr1,
            reg::ICSCR2 => self.tree.icscr2,
            reg::ICSCR3 => self.tree.icscr3,
            reg::CFGR1 => self.mco | self.stop_wake_up | self.tree.sws << 2 | self.sw,
            reg::CFGR2 => self.tree.cfgr2 | self.dpre(),
            reg::CFGR3 => self.tree.cfgr3,
            reg::PLL1CFGR..=reg::PLL3FRACR => {
                let (index, pll) = self.pll_at(offset);
                match &PLLS[index] {
                    registers if offset == registers.cfgr => pll.cfgr,
                    registers if offset == registers.divr => pll.divr,
                    _ => pll.fracr,
                }
            }
            reg::CIER => self.cier,
            reg::CIFR => self.cifr,
            reg::CCIPR1 => self.ccipr[0],
            reg::CCIPR2 => self.ccipr[1],
            reg::CCIPR3 => self.ccipr[2],
            reg::SRDAMR => self.srdamr,
            reg::CSR => self.csr,
            reg::BDCR => self.backup.read(cx.clock.time_of_edge(cx.cycle), cx.shared::<Shared>()),
            // Write-only, and RAZ without TrustZone.
            reg::CICR | reg::SECCFGR | reg::PRIVCFGR => 0,
            _ => {
                let enable = self.enables.iter().find(|enable| enable.offset == offset);
                let fixed = FIXED.iter().find(|register| register.0 == offset);
                let value = enable.map(|enable| enable.value).or(self.resets.read(offset));
                let value = value.or(fixed.map(|register| register.1));
                return value.ok_or_else(|| self.names.no_model(offset));
            }
        })
    }

    /// Take a new clock tree, or refuse it and change nothing.
    fn switch(&mut self, tree: Tree, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // With the HSE from a clock on OSC_IN as SYSCLK, HCLK has its edges.
        self.switch_at(tree, self.hse.edges().filter(|_| tree.sws == HSE), cx)
    }

    /// The same, with the edges of a new SYSCLK at `phase` and whole periods
    /// from it, if that is given.
    fn switch_at(
        &mut self,
        tree: Tree,
        phase: Option<Time>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let rate = self.hclk(tree);
        let sysclk_hz = self.sysclk(tree, 1).nominal_hz;
        let ruled_out = self.ruled_out(tree);
        let now = cx.clock.time_of_edge(cx.cycle);
        if sysclk_hz != cx.shared::<Shared>().u5.booster.sysclk_hz {
            booster_check(sysclk_hz, cx);
        }
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        clocks.settle(now)?;
        if let Some(fault) = &ruled_out[clocks.range() - 1] {
            return Err(fault.clone());
        }
        let changed = rate != clocks.rate();
        let old = [clocks.apb_divider(), clocks.apb2_divider(), clocks.apb3_divider()];
        let new = tree.apb_dividers();
        let set = |clocks: &mut crate::clocks::Clocks, [pclk1, pclk2, pclk3]: [u64; 3]| {
            clocks.apb_divider_set(pclk1)?;
            clocks.apb2_divider_set(pclk2)?;
            clocks.apb3_divider_set(pclk3)
        };
        let result = set(clocks, new);
        if let Err(fault) =
            result.and_then(|()| if changed { clocks.hclk_set(rate) } else { Ok(()) })
        {
            set(clocks, old).expect("it was allowed a moment ago");
            return Err(fault);
        }
        clocks.ruled_out = ruled_out;
        if new != old {
            cx.shared_mut::<Shared>().gates.pclk_changed();
        }
        match phase {
            Some(phase) if changed || tree.sws != self.tree.sws => {
                cx.clock_switch(cx.cycle + 1, rate, phase);
            }
            None if changed => cx.frequency_set(cx.cycle, rate),
            _ => {}
        }
        if changed || tree.sws != self.tree.sws || (tree.cfgr2 ^ self.tree.cfgr2) & HPRE != 0 {
            let edge = phase.unwrap_or_else(|| cx.time());
            let prescaler = hpre(tree.cfgr2);
            cx.shared_mut::<Shared>().hpre = prescaler;
            gate::sysclk_follow(gate::sysclk(prescaler, rate.hz, edge), cx);
        }
        self.tree = tree;
        self.publish(cx);
        ramcfg::check(cx);
        Ok(())
    }

    /// Switch the system clock to the one SW asks for, if it is ready, or
    /// have the chip poll RCC when it will be.
    fn sw_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.sw == self.tree.sws {
            return Ok(());
        }
        let Some(at) = self.source(self.sw).and_then(Oscillator::ready_at) else { return Ok(()) };
        if cx.clock.time_of_edge(cx.cycle) >= at {
            let tree = Tree { sws: self.sw, ..self.tree };
            self.step_check(tree, cx);
            return self.switch(tree, cx);
        }
        if let Some(waker) = &self.waker {
            let cycle = cx.clock.edge_at_or_after(at);
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
        Ok(())
    }

    /// Set the flags of the clocks that have become ready since their enable
    /// was set, and have the chip poll RCC when the next will.
    ///
    /// RM0456 rev 7 table 118: none of the interrupts has the chip leave Stop
    /// mode. The flag of an LSI or LSE that gets ready there rises as RCC
    /// wakes.
    fn flags_update(&mut self, cx: &mut BusCx) {
        self.secure_flags = secure_ready_flags(cx.shared::<Shared>());
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut next: Option<Time> = None;
        for (index, flag) in FLAGS.into_iter().enumerate() {
            let Some(at) = self.ready_at(flag, cx.shared::<Shared>()) else { continue };
            let enabled = self.cier & flag != 0 && at > self.enabled_at[index];
            if !enabled || self.is_stopped || self.flagged[index] == Some(at) {
                continue;
            }
            if at <= now {
                self.cifr |= flag;
                self.flagged[index] = Some(at);
            } else {
                next = Some(next.map_or(at, |next| next.min(at)));
            }
        }
        let cycle = next.map(|at| cx.clock.edge_at_or_after(at));
        if cycle != self.flag_wait {
            if let Some(old) = self.flag_wait {
                cx.wait(WaitRequest::Cancel(1, WaitFor::Cycle(old)));
            }
            if let (Some(cycle), Some(waker)) = (cycle, &self.waker) {
                cx.wait(WaitRequest::Wait(1, WaitFor::Cycle(cycle), waker.clone()));
            }
            self.flag_wait = cycle;
        }
    }

    /// The oscillators that RCC_CFGR1's STOPWUCK and STOPKERWUCK have the
    /// hardware switch on as the chip wakes from Stop mode or the HSE fails, as
    /// bits of RCC_CR, and which of them is SYSCLK then, by its SW (section
    /// 11.8.1).
    fn backup(&self) -> (u32, u32) {
        let on_hsi16 = self.stop_wake_up & STOPWUCK != 0;
        let msis = if on_hsi16 { 0 } else { MSISON };
        let msik = if self.stop_wake_up == STOP_WAKE_UP { 0 } else { MSIKON };
        let hsi16 = if self.stop_wake_up == 0 { 0 } else { HSION };
        (msis | msik | hsi16, if on_hsi16 { HSI16 } else { MSIS })
    }

    /// Go into Stop mode: the oscillators but the LSI and the LSE stop, and
    /// SYSCLK is the clock that the chip wakes on, with which its cycles count
    /// time until then.
    fn stop(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().lpms > 2 && self.tree.cr & (HSIKERON | MSIKERON) != 0 {
            return refused(
                "Stop 3 mode with HSIKERON or MSIKERON set, which RM0456 rev 7 section 11.8.1 \
                 wants clear",
            );
        }
        self.stop_clocks_check(cx);
        self.kernels.stop_check(&self.ccipr, &self.kept(), cx)?;
        let has_fast_msik = self.tree.msi_ranges()[1] == 0;
        if has_fast_msik && self.kernels.is_for_stop(Source::Msik, &self.ccipr, cx) {
            return refused(
                "Stop mode with a peripheral that is to work there on MSIK at 48 MHz, which the \
                 wake-up slows down to 24 MHz",
            );
        }
        self.mco_stop_check()?;
        let now = cx.clock.time_of_edge(cx.cycle);
        let off = MSISON | MSIKON | HSION | HSI48ON | SHSION | HSEON | PLLS_ON;
        let (starts, sws) = self.backup();
        let cr = self.tree.cr & !off | starts;
        let mut icscr1 = self.tree.icscr1;
        for range in [MSISRANGE, MSIKRANGE] {
            if icscr1 & MSIRGSEL != 0 && icscr1 & range == 0 {
                icscr1 |= range & range >> 3;
            }
        }
        let had_hse = self.tree.cr & HSEON != 0;
        let plls = self.tree.plls.map(Pll::stopped);
        self.switch(Tree { cr, icscr1, sws, plls, ..self.tree }, cx)?;
        self.sw = sws;
        self.is_stopped = true;
        cx.shared_mut::<Shared>().u5.wakes_on_hsi16 = sws == HSI16;
        if had_hse {
            self.hse.switch(false, self.waker.as_ref(), cx);
        }
        let own = [&mut self.msis, &mut self.hsi48];
        for clock in own.into_iter().chain(&mut self.shsi).chain(&mut self.plls) {
            clock.request(Requester::Rcc, false, now);
        }
        self.stop_follow(cx);
        self.counted_publish(cx.shared_mut::<Shared>());
        self.publish(cx);
        Ok(())
    }

    /// Report a clock that is on as the chip goes into Stop 2 or Stop 3 mode,
    /// where a wake-up request then may hang it.
    ///
    /// ES0499 rev 12 section 2.2.5, on revisions X and W (table 3).
    fn stop_clocks_check(&self, cx: &mut BusCx) {
        let is_on = self.tree.cr & (PLL2ON | PLL3ON | HSI48ON | SHSION) != 0;
        if self.may_hang && is_on && cx.shared::<Shared>().lpms >= 2 {
            let by = "Stop 2 or Stop 3 mode with PLL2, PLL3, the HSI48 or the SHSI on, which may \
                      hang the chip (ES0499 rev 12 section 2.2.5)";
            cx.report(Finding::erratum(cx.time(), by));
        }
    }

    /// The oscillators that HSIKERON and MSIKERON keep on in Stop mode.
    fn kept(&self) -> Vec<Source> {
        let kept = [(HSIKERON, Source::Hsi16), (MSIKERON, Source::Msik)].into_iter();
        kept.filter(|&(keron, _)| self.tree.cr & keron != 0).map(|(_, source)| source).collect()
    }

    /// In Stop mode, run the HSI16 and MSIK while a peripheral asks for them or
    /// HSIKERON and MSIKERON keep them on, and clock the peripherals that work
    /// there. Run the clock that the chip wakes on while a DMA asks for the bus
    /// clocks, "depending on the oscillator selected by STOPWUCK" (section
    /// 11.4.24).
    fn stop_follow(&mut self, cx: &mut BusCx) {
        let now = cx.time();
        let msi = self.msi.in_mode(self.tree);
        let [msis, msik] = self.tree.msi_ranges().map(|range| msi.oscillator(range));
        let hsi16 = self.hsi16_off();
        let kept = self.kept();
        let shared = cx.shared::<Shared>();
        let (bus, on_hsi16) = (shared.gates.bus_asked(), shared.u5.wakes_on_hsi16);
        let is_kept = |source| kept.contains(&source).then_some(now);
        let asked = |source| self.kernels.asked(source, &self.ccipr, cx).or(is_kept(source));
        let for_hsi16 = asked(Source::Hsi16).or(bus.filter(|_| on_hsi16));
        for (clock, off, asked) in [
            (&mut self.hsi16, hsi16, for_hsi16),
            (&mut self.msik, msik, asked(Source::Msik)),
            (&mut self.msis, msis, bus.filter(|_| !on_hsi16)),
        ] {
            match asked {
                Some(since) if clock.started().is_none() => {
                    *clock = off;
                    clock.request(Requester::Rcc, true, since);
                }
                Some(_) => {}
                None => clock.request(Requester::Rcc, false, now),
            }
        }
        self.kernels.stop_follow(&self.ccipr, &self.clocks(), &kept, cx);
        // A change of what the peripherals share polls them, and RCC, again.
        let counted = &cx.shared::<Shared>().u5.counted;
        let published = [&counted.hsi16, &counted.msik].map(|it| it.as_ref()?.started());
        if published != [&self.hsi16, &self.msik].map(Oscillator::started) {
            self.counted_publish(cx.shared_mut::<Shared>());
        }
        let sysclk = if on_hsi16 { &self.hsi16 } else { &self.msis }.ready_at();
        if cx.shared::<Shared>().u5.sysclk_in_stop != sysclk {
            cx.shared_mut::<Shared>().u5.sysclk_in_stop = sysclk;
        }
    }

    /// Wake from Stop mode: the oscillators that are to run start, but those
    /// that run for a peripheral already.
    fn wake(&mut self, cx: &mut BusCx) {
        self.is_stopped = false;
        let now = cx.clock.time_of_edge(cx.cycle);
        let msi = self.msi.in_mode(self.tree);
        let [msis, msik] = self.tree.msi_ranges().map(|range| msi.oscillator(range));
        if self.msis.started().is_none() {
            self.msis = msis;
        }
        if self.msik.started().is_none() {
            self.msik = msik;
        }
        if self.hsi16.started().is_none() {
            self.hsi16 = self.hsi16_off();
        }
        for (on, clock) in
            [(MSISON, &mut self.msis), (MSIKON, &mut self.msik), (HSION, &mut self.hsi16)]
        {
            clock.request(Requester::Rcc, self.tree.cr & on != 0, now);
        }
        self.counted_publish(cx.shared_mut::<Shared>());
        self.kernels_follow(cx);
        self.publish(cx);
    }

    /// Have the peripherals follow the HSI16, MSIK and the PLLs as they start
    /// again.
    fn kernels_follow(&self, cx: &mut BusCx) {
        self.kernels.follow(&self.ccipr, &self.clocks(), cx);
    }

    /// The HSI16, MSIK, the HSE, the HSI48 and the outputs of the PLLs, for the
    /// peripherals that run from them.
    fn clocks(&self) -> Ready<'_> {
        Ready {
            hsi16: Some(&self.hsi16),
            lse: None,
            msik: Some(&self.msik),
            hse: self.hse.oscillator(),
            hsi48: Some(&self.hsi48),
            plls: self.pll_kernels(),
        }
    }

    /// The enable bits in RCC_CR of SYSCLK's clock, and of PLL1's source while
    /// it is PLL1's.
    ///
    /// "When a clock source is used directly or through the PLL as a system
    /// clock, it is not possible to stop it" (section 11.4.9).
    fn system_on(&self) -> u32 {
        match self.tree.sws {
            MSIS => MSISON,
            HSI16 => HSION,
            HSE => HSEON,
            _ => {
                PLL1ON
                    | match self.tree.plls[0].cfgr & pll::SRC {
                        FROM_MSIS => MSISON,
                        FROM_HSI16 => HSION,
                        FROM_HSE => HSEON,
                        _ => 0,
                    }
            }
        }
    }

    /// Refuse a write of RCC_CR that clears `stops` if one of the clocks is in
    /// use.
    fn stops_check(&self, stops: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if stops & HSEON != 0 {
            self.rtc_hse_check(cx)?;
        }
        if [(MSISON, MSIS), (HSION, HSI16), (HSEON, HSE), (PLL1ON, PLL1)]
            .iter()
            .any(|&(on, sw)| stops & on != 0 && self.sw == sw)
        {
            return refused("switching a clock off that is asked to be SYSCLK");
        }
        if stops & MSISON != 0 && self.feeds(FROM_MSIS, cx)
            || stops & HSION != 0 && self.feeds(FROM_HSI16, cx)
            || stops & HSEON != 0 && self.feeds(FROM_HSE, cx)
        {
            return refused("switching off the source of a PLL or the booster while it runs");
        }
        let outputs = [
            (MSISON, outputs::MSIS),
            (MSIKON, outputs::MSIK),
            (HSION, outputs::HSI16),
            (HSI48ON, outputs::HSI48),
            (HSEON, outputs::HSE_OUT),
            (PLL1ON, outputs::PLL1_R),
        ];
        if outputs.iter().any(|&(on, sel)| stops & on != 0 && self.mcosel() == sel) {
            return refused("switching off a clock that MCO carries (RCC_CFGR1 MCOSEL)");
        }
        if stops & MSIKON != 0 && self.is_msik_used(cx) {
            return refused(MSIK_USED);
        }
        if stops & HSION != 0 && self.kernels.is_used(Source::Hsi16, &self.ccipr, cx) {
            return refused(
                "switching off the HSI16 while a peripheral with it as kernel clock is clocked in \
                 RCC",
            );
        }
        if stops & HSEON != 0 && cx.shared::<Shared>().u5.counted.has_user(Source::Hse) {
            return refused("switching off the HSE while an ADC or the DAC runs from it");
        }
        if stops & HSEON != 0 && self.kernels.is_used(Source::Hse, &self.ccipr, cx) {
            return refused(
                "switching off the HSE while the FDCAN with it as kernel clock is clocked in RCC",
            );
        }
        if stops & HSI48ON != 0 && self.kernels.is_used(Source::Hsi48, &self.ccipr, cx) {
            return refused(
                "switching off the HSI48 while the SDMMC with it as kernel clock is clocked in RCC",
            );
        }
        Ok(())
    }

    /// Start and stop the PLLs among `plls` whose bits a write of RCC_CR sets
    /// and clears, `starts` and `stops`.
    ///
    /// "Before enabling the PLLs, make sure that the reference frequency
    /// (refx_ck) provided to the PLL is stable" (section 11.4.6).
    fn plls_switch(
        &self,
        plls: &mut [Pll; 3],
        starts: u32,
        stops: u32,
        now: Time,
    ) -> Result<(), PeripheralFault> {
        for (index, pll) in plls.iter_mut().enumerate() {
            let on = PLLS[index].on;
            if starts & on != 0 {
                if self.pll_oscillator(*pll).is_some_and(|clock| !clock.ready(now)) {
                    return refused(of_pll!(
                        index,
                        "",
                        " on a source that is not ready (RM0456 rev 7 section 11.4.6)"
                    ));
                }
                // TODO: measure on hardware: which fraction such a PLL runs
                // with.
                if pll.cfgr & FRACEN != 0 && pll.latched != pll.fracr {
                    return refused(of_pll!(
                        index,
                        "",
                        " on again with a fraction that PLLxFRACEN, still set, did not latch since \
                         (RM0456 rev 7 section 11.4.6)"
                    ));
                }
                *pll = pll.started();
            } else if stops & on != 0 {
                *pll = pll.stopped();
            }
        }
        Ok(())
    }

    /// Take a new RCC_CR, section 11.8.1.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CR_KEPT | CR_READY) != 0 {
            return refused(RESERVED);
        }
        if self.tree.cr & HSEON != 0 && (value ^ self.tree.cr) & (HSEBYP | HSEEXT) != 0 {
            return refused("a change of RCC_CR's HSEBYP or HSEEXT while HSEON is set");
        }
        // CSSON "is set only and is cleared by reset".
        let kept = self.tree.cr & (CSSON | self.system_on());
        let value = self.msi_pll_check(value | kept, cx)?;
        if value & SHSION != 0 && self.shsi.is_none() {
            return refused("RCC_CR's SHSION on a chip without the SAES");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let old = self.tree;
        let mut tree = Tree { cr: value & CR_KEPT, ..old };
        let (starts, stops) = (tree.cr & !self.tree.cr, self.tree.cr & !tree.cr);
        self.stops_check(stops, cx)?;
        self.plls_switch(&mut tree.plls, starts, stops, now)?;
        let clocks = [
            (MSISON, Some(&self.msis)),
            (MSIKON, Some(&self.msik)),
            (HSION, Some(&self.hsi16)),
            (HSI48ON, Some(&self.hsi48)),
            (SHSION, self.shsi.as_ref()),
            (HSEON, self.hse.oscillator()),
        ];
        let is_ready = |clock: Option<&Oscillator>| clock.is_some_and(|clock| clock.ready(now));
        if clocks.iter().any(|&(on, clock)| starts & on != 0 && is_ready(clock)) {
            // TODO: measure on hardware: whether an oscillator starts again
            // from the beginning when it is switched on before its ready flag
            // drops.
            return refused("switching a clock on again before its ready flag in RCC_CR drops");
        }
        if starts & HSEON != 0 {
            self.hse = Hse::find(value, cx)?;
        }
        self.counted_check(tree, cx)?;
        self.switch(tree, cx)?;
        self.msi_follow(old);
        if (starts | stops) & HSEON != 0 {
            self.hse.switch(starts & HSEON != 0, self.waker.as_ref(), cx);
        }
        let msi = self.msi.in_mode(tree);
        let [msis, msik] = tree.msi_ranges().map(|range| msi.oscillator(range));
        let hsi16 = self.hsi16_off();
        let [pll1, pll2, pll3] =
            tree.plls.map(|pll| pll_off(self.locks[usize::from(pll.latched != 0)]));
        let (hsi48, shsi) = (self.hsi48_off(), self.shsi.clone());
        let [on_1, on_2, on_3] = &mut self.plls;
        for (on, clock, off) in [
            (MSISON, &mut self.msis, msis),
            (MSIKON, &mut self.msik, msik),
            (HSION, &mut self.hsi16, hsi16),
            (HSI48ON, &mut self.hsi48, hsi48),
            (PLL1ON, on_1, pll1),
            (PLL2ON, on_2, pll2),
            (PLL3ON, on_3, pll3),
        ]
        .into_iter()
        .chain(self.shsi.as_mut().zip(shsi).map(|(clock, off)| (SHSION, clock, off)))
        {
            if starts & on != 0 {
                *clock = off;
                clock.request(Requester::Rcc, true, now);
            } else if stops & on != 0 {
                clock.request(Requester::Rcc, false, now);
            }
        }
        self.counted_publish(cx.shared_mut::<Shared>());
        self.kernels_follow(cx);
        self.publish(cx);
        self.sw_follow(cx)
    }

    /// The value of RCC_CR that a write of `value` gives, by the rules for the
    /// MSI's PLL mode.
    ///
    /// Section 11.8.1: "A hardware protection prevents from enabling MSIPLLEN
    /// if LSE is not ready", and MSIPLLSEL "can be written only when the MSI
    /// PLL mode is disabled".
    fn msi_pll_check(&self, value: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        if self.tree.cr & MSIPLLEN != 0 {
            return if (value ^ self.tree.cr) & MSIPLLSEL == 0 || value & MSIPLLEN == 0 {
                Ok(value)
            } else {
                refused("a change of RCC_CR's MSIPLLSEL while MSIPLLEN is set")
            };
        }
        if value & MSIPLLEN == 0 || !self.backup.lse_ready(now) {
            return Ok(value & !MSIPLLEN);
        }
        if self.tree.icscr2 != ICSCR2_RESET {
            return refused(TRIMMED_PLL_MODE);
        }
        match self.backup.lse_sys(now) {
            None => refused(
                "the MSI's PLL mode (RCC_CR MSIPLLEN) before RCC_BDCR's LSESYSRDY is set (RM0456 \
                 rev 7 section 11.4.7)",
            ),
            Some(lse) if lse.hz() != crystal::LSE_HZ => {
                refused("the MSI's PLL mode (RCC_CR MSIPLLEN) with an LSE of no 32.768 kHz")
            }
            Some(_) => Ok(value),
        }
    }

    /// Refuse `tree` if it changes the frequency of MSIK or of PLL2's output R
    /// while a peripheral counts it, or of an output of a PLL that clocks one.
    fn counted_check(&self, tree: Tree, cx: &BusCx) -> Result<(), PeripheralFault> {
        let changes = self.msi.rates(tree)[1] != self.msi.rates(self.tree)[1];
        if changes && cx.shared::<Shared>().u5.counted.has_user(Source::Msik) {
            return refused("a change of MSIK's frequency while an LPTIM counts its edges");
        }
        if self.pll2_r_hz(tree) != self.pll2_r_hz(self.tree)
            && cx.shared::<Shared>().u5.counted.has_user(Source::Pll2R)
        {
            return refused(
                "PLL2's output R stopping or changing its frequency while an ADC or the DAC runs \
                 from it",
            );
        }
        let rates = self.pll_kernels_hz(self.tree).into_iter().zip(self.pll_kernels_hz(tree));
        for ((old, new), (source, ..)) in rates.zip(KERNEL_OUTPUTS) {
            // One that is off since Stop mode may start again.
            if old.is_some() && new != old && self.kernels.is_used(source, &self.ccipr, cx) {
                return refused(
                    "an output of a PLL stopping or changing its frequency while a peripheral \
                     with it as kernel clock is clocked in RCC",
                );
            }
        }
        Ok(())
    }

    /// Take the trimming in `tree`, of RCC_ICSCR2 or RCC_ICSCR3, sections
    /// 11.8.3 and 11.8.4.
    fn trim(&mut self, tree: Tree, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let old = self.tree;
        if old.cr & MSIPLLEN != 0 && tree.icscr2 != ICSCR2_RESET {
            return refused(TRIMMED_PLL_MODE);
        }
        self.counted_check(tree, cx)?;
        let changes_hsi16 = tree.icscr3 != old.icscr3;
        if changes_hsi16 && cx.shared::<Shared>().u5.counted.has_user(Source::Hsi16) {
            return refused("trimming the HSI16 while an LPTIM counts its edges");
        }
        self.switch(tree, cx)?;
        self.msi_follow(old);
        if let (true, Some(at)) = (changes_hsi16, self.hsi16.ready_at()) {
            self.hsi16 = Oscillator::new(self.hsi_rate(self.tree).hz, Time::ZERO, STOP_CYCLES);
            self.hsi16.request(Requester::Rcc, true, at);
        }
        self.counted_publish(cx.shared_mut::<Shared>());
        self.kernels_follow(cx);
        Ok(())
    }

    /// Have MSIS and MSIK run at the frequencies that the clock tree has, after
    /// the change from `old`.
    fn msi_follow(&mut self, old: Tree) {
        let msi = self.msi.in_mode(self.tree);
        let (old, new) = (self.msi.rates(old), self.msi.rates(self.tree));
        let ranges = self.tree.msi_ranges();
        for (index, clock) in [&mut self.msis, &mut self.msik].into_iter().enumerate() {
            if let (true, Some(at)) = (old[index] != new[index], clock.ready_at()) {
                *clock = msi.running(ranges[index], at);
            }
        }
    }

    /// Clear MSIPLLEN, as the LSE is switched off.
    fn msi_pll_end(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let old = self.tree;
        self.switch(Tree { cr: old.cr & !MSIPLLEN, ..old }, cx)?;
        self.msi_follow(old);
        self.counted_publish(cx.shared_mut::<Shared>());
        self.kernels_follow(cx);
        Ok(())
    }

    /// Take a new RCC_BDCR, with DBP set.
    fn bdcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is_used = |source| self.kernels.is_used(source, &self.ccipr, cx);
        let is_output = |sel| self.mcosel() == sel;
        let used = (
            is_used(Source::Lse) || is_output(outputs::LSE),
            is_used(Source::Lsi) || is_output(outputs::LSI),
        );
        let locks = self.tree.cr & MSIPLLEN != 0;
        let ends = locks && value & LSEON == 0;
        if locks && !ends && value & LSESYSEN == 0 {
            return refused("clearing RCC_BDCR's LSESYSEN while RCC_CR's MSIPLLEN is set");
        }
        if ends {
            self.counted_check(Tree { cr: self.tree.cr & !MSIPLLEN, ..self.tree }, cx)?;
        }
        self.backup.write(value, used, cx)?;
        self.backup_sram_follow(cx);
        self.rtc_hse_publish(cx);
        if ends { self.msi_pll_end(cx) } else { Ok(()) }
    }

    /// Take a new RCC_PLLxCFGR, sections 11.8.9 to 11.8.11, of the PLL with the
    /// index `index`. The PLL's outputs may change while it runs, but for the
    /// one that clocks the system, and PLLxFRACEN once it has locked.
    // TODO: measure on hardware what a write to the others does while the PLL
    // is on. The manual says that they "can be written only when the PLL1 is
    // disabled".
    fn pllcfgr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & !pll::CFGR != 0 || index != 0 && value & pll::MBOOST != 0 {
            return refused(RESERVED);
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let new = self.tree.plls[index].with_cfgr(value);
        if new.booster_divider().is_none() {
            return refused("a reserved value of RCC_PLL1CFGR's PLL1MBOOST");
        }
        let changed = value ^ self.tree.plls[index].cfgr;
        if self.tree.cr & PLLS[index].on != 0 {
            if changed & !(pll::OUTPUTS | FRACEN) != 0 {
                return pll_runs(index);
            }
            if changed & FRACEN != 0 && !self.plls[index].ready(now) {
                return refused(of_pll!(
                    index,
                    "a change of PLLxFRACEN before ",
                    " is ready (RM0456 rev 7 section 11.4.6)"
                ));
            }
        }
        if index == 0 {
            let boosts = cx.shared::<Shared>().u5.booster.is_on();
            if boosts && changed & (pll::SRC | pll::MBOOST) != 0 {
                return refused("a change of the booster's clock while the booster is on");
            }
            if value & pll::REN == 0 && self.mcosel() == outputs::PLL1_R {
                return refused("switching off PLL1's output R while MCO carries it");
            }
            if value & pll::REN == 0 && (self.sw == PLL1 || self.tree.sws == PLL1) {
                return refused(
                    "switching off PLL1's output R while it is SYSCLK or is asked to be",
                );
            }
        }
        self.pll_switch(index, new, cx)?;
        if changed & !value & FRACEN != 0 {
            self.fracen_cleared[index] = now;
        }
        Ok(())
    }

    /// Take `pll` as the settings of the PLL with the index `index`.
    fn pll_switch(
        &mut self,
        index: usize,
        pll: Pll,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let mut tree = self.tree;
        tree.plls[index] = pll;
        self.counted_check(tree, cx)?;
        self.switch(tree, cx)?;
        self.counted_publish(cx.shared_mut::<Shared>());
        Ok(())
    }

    /// Take a new RCC_PLLxDIVR, sections 11.8.12, 11.8.14 and 11.8.16.
    fn plldivr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & !pll::DIVR != 0 {
            return refused(RESERVED);
        }
        let pll = self.tree.plls[index];
        if self.tree.cr & PLLS[index].on != 0 && value != pll.divr {
            return pll_runs(index);
        }
        self.pll_switch(index, Pll { divr: value, ..pll }, cx)
    }

    /// Take a new RCC_PLLxFRACR, sections 11.8.13, 11.8.15 and 11.8.17.
    ///
    /// "PLLxFRACN must only be updated by software when PLLxFRACEN is 0", and
    /// while the PLL runs, three periods of its input after that (section
    /// 11.4.6).
    fn pllfracr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & !pll::FRACR != 0 {
            return refused(RESERVED);
        }
        let pll = self.tree.plls[index];
        if value != pll.fracr {
            if pll.cfgr & FRACEN != 0 {
                return refused(of_pll!(
                    index,
                    "a change of ",
                    "'s fraction while its PLLxFRACEN is set (RM0456 rev 7 section 11.4.6)"
                ));
            }
            let now = cx.clock.time_of_edge(cx.cycle);
            let source = self.pll_source(self.tree, pll);
            let source = source.filter(|_| self.tree.cr & PLLS[index].on != 0);
            let is_early = source.is_some_and(|(rate, divider)| {
                now < self.fracen_cleared[index] + pll.three_inputs(rate.hz / divider)
            });
            if is_early {
                return refused(of_pll!(
                    index,
                    "a change of ",
                    "'s fraction within three periods of its input after PLLxFRACEN is cleared \
                     (RM0456 rev 7 section 11.4.6)"
                ));
            }
        }
        self.tree.plls[index].fracr = value;
        Ok(())
    }

    /// The HSI16, off.
    fn hsi16_off(&self) -> Oscillator {
        Oscillator::new(self.hsi_rate(self.tree).hz, self.hsi.start_up, STOP_CYCLES)
    }

    /// Take a new RCC_ICSCR1, section 11.8.2. MSICAL is read-only, and writing
    /// 0 to MSIRGSEL "has no effect".
    fn icscr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(MSISRANGE | MSIKRANGE | MSIRGSEL | MSIBIAS | MSICAL) != 0 {
            return refused(RESERVED);
        }
        let value = value & !MSICAL | self.tree.icscr1 & MSIRGSEL;
        let was = self.tree;
        let tree = Tree { icscr1: value, ..was };
        let now = cx.clock.time_of_edge(cx.cycle);
        let (old, new) = (self.tree.msi_ranges(), tree.msi_ranges());
        let starting = |clock: &Oscillator| clock.ready_at().is_some_and(|at| now < at);
        let clocks = [&self.msis, &self.msik];
        if (0..2).any(|index| old[index] != new[index] && starting(clocks[index])) {
            return refused(
                "a change of the range of MSIS or MSIK before it is ready (RM0456 rev 7 section \
                 11.8.2)",
            );
        }
        if old[0] != new[0] && self.feeds(FROM_MSIS, cx) {
            return refused(
                "a change of the range of MSIS while a PLL or the booster runs from it",
            );
        }
        if old[1] != new[1] && self.is_msik_used(cx) {
            return refused(MSIK_USED);
        }
        self.counted_check(tree, cx)?;
        self.switch(tree, cx)?;
        self.msi_follow(was);
        self.counted_publish(cx.shared_mut::<Shared>());
        self.kernels_follow(cx);
        Ok(())
    }

    /// Take a new RCC_CFGR1, section 11.8.6.
    fn cfgr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(SW | SWS | STOP_WAKE_UP | MCO) != 0 {
            return refused(RESERVED);
        }
        let (old, old_mco) = (self.sw, self.mco);
        if value & SW == PLL1 && self.tree.plls[0].cfgr & pll::REN == 0 {
            return refused("PLL1 as SYSCLK with its output R off (RCC_PLL1CFGR PLL1REN)");
        }
        self.stop_wake_up_check(value)?;
        self.mco_write(value & MCO, cx)?;
        self.sw = value & SW;
        if let Err(fault) = self.sw_follow(cx) {
            (self.sw, self.mco) = (old, old_mco);
            return Err(fault);
        }
        self.stop_wake_up = value & STOP_WAKE_UP;
        Ok(())
    }

    /// Take a new RCC_CFGR2 or RCC_CFGR3, sections 11.8.7 and 11.8.8, which
    /// `tree` has.
    fn prescalers_write(&mut self, tree: Tree, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if tree.cfgr3 & AHB3DIS != 0 {
            return refused("switching off the clock of AHB3 (RCC_CFGR3 AHB3DIS), RCC's own");
        }
        if tree.cfgr2 & !(HPRE | PPRE1 | PPRE2 | CFGR2_DIS) != 0
            || tree.cfgr3 & !(PPRE3 | APB3DIS) != 0
        {
            return refused(RESERVED);
        }
        if hpre(tree.cfgr2) != hpre(self.tree.cfgr2)
            && cx.shared::<Shared>().u5.counted.has_user(Source::Sysclk)
        {
            return refused("a change of HPRE while an ADC or the DAC runs from SYSCLK");
        }
        for enable in &self.enables {
            if enable.value & tree.stopped_enables(enable.offset) != 0 {
                return refused(
                    "switching off the clock of a bus (RCC_CFGR2 or RCC_CFGR3) with a peripheral \
                     on it enabled",
                );
            }
        }
        self.step_check(tree, cx);
        self.switch(tree, cx)
    }

    /// What DPRE of RCC_CFGR2 reads as.
    fn dpre(&self) -> u32 {
        if self.is_u595 { DPRE_RESET } else { 0 }
    }

    /// Report a step of HCLK to that of `tree` by more than [`MOST_STEP_HZ`],
    /// at once or within [`STEP_WAIT`]. "In other VOS ranges, there is no
    /// limitation".
    fn step_check(&mut self, tree: Tree, cx: &mut BusCx) {
        if !self.is_u595 {
            return;
        }
        let hclk = |tree| self.hclk(tree).nominal_hz;
        let (old, new) = (hclk(self.tree), hclk(tree));
        if old == new {
            return;
        }
        let now = cx.time();
        self.left.retain(|&(until, _)| now < until + STEP_WAIT);
        self.left.push((now, old));
        let is_far = self.left.iter().any(|&(_, hz)| hz.abs_diff(new) > MOST_STEP_HZ);
        if is_far && cx.shared::<Shared>().clocks.range() == 1 {
            cx.report(Finding {
                kind: FindingKind::SpeedGrade,
                net: None,
                time: now,
                by: "HCLK changing by more than 80 MHz within 5 µs in voltage range 1 (RM0456 \
                     rev 7 section 10.5.4)",
                component: (),
            });
        }
    }

    /// Take a new RCC_CIER, section 11.8.18.
    fn cier_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !READY_FLAGS != 0 {
            return refused(RESERVED);
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        for (index, flag) in FLAGS.into_iter().enumerate() {
            if value & !self.cier & flag != 0 {
                self.enabled_at[index] = now;
            }
        }
        self.cier = value;
        Ok(())
    }

    /// Take the bits `mask` covers of a write of `value` to RCC_CSR, section
    /// 11.8.50. The reset flags are read-only.
    fn csr_write(&mut self, mask: u32, value: u32) -> Result<(), PeripheralFault> {
        let ranges = MSISSRANGE | MSIKSRANGE;
        if value & !(RESET_FLAGS | RMVF | ranges) != 0 {
            return refused(RESERVED);
        }
        let new = self.csr & !mask | value;
        if (new ^ self.csr) & ranges != 0 {
            if self.tree.icscr1 & MSIRGSEL == 0 {
                return refused(
                    "changing RCC_CSR's MSISSRANGE or MSIKSRANGE with RCC_ICSCR1's MSIRGSEL clear",
                );
            }
            if [new >> 12, new >> 8].iter().any(|range| !(4..=8).contains(&(range & 0b1111))) {
                return refused("a reserved value of RCC_CSR's MSISSRANGE or MSIKSRANGE");
            }
            self.csr = self.csr & !ranges | new & ranges;
        }
        if value & RMVF != 0 {
            self.csr &= !RESET_FLAGS;
        }
        Ok(())
    }

    /// Report erratum 2.2.15 of ES0499 rev 12 as RCC_AHB2RSTR1 becomes `new`,
    /// with the bits `sets` set: "OTG_FS is fully reset when both OTGRST and
    /// DCMI_PSSIRST bits are set", and only in part with one of them.
    fn otg_reset_check(&self, sets: u32, new: u32, cx: &mut BusCx) {
        const DCMI_PSSIRST: u32 = 1 << 12;
        const OTGRST: u32 = 1 << 14;
        const BOTH: u32 = DCMI_PSSIRST | OTGRST;
        // That of the DCMI matters to an OTG_FS in use.
        let matters = sets & OTGRST != 0 || sets & DCMI_PSSIRST != 0 && self.usb_gate.is_on(cx);
        if self.halves_otg_reset && matters && new & BOTH != BOTH {
            let by = "the OTG_FS reset in part, by OTGRST or DCMI_PSSIRST of RCC_AHB2RSTR1 \
                      without the other (ES0499 rev 12 section 2.2.15)";
            cx.report(Finding::erratum(cx.time(), by));
        }
    }

    /// Take a new value of the enable register at `offset`.
    fn write_enable(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut plls = self.pll_kernels();
        plls.retain(|(_, clock)| clock.ready(now));
        let Some(enable) = self.enables.iter_mut().find(|enable| enable.offset == offset) else {
            return Err(self.names.no_model(offset));
        };
        let mask = enable.gates.iter().fold(enable.memories, |mask, (bit, _)| mask | bit);
        if value & !mask != 0 {
            return refused("setting a reserved bit in an RCC clock enable register");
        }
        if value & self.tree.stopped_enables(offset) != 0 {
            return refused(
                "enabling a peripheral on a bus whose clock is off (RCC_CFGR2 or RCC_CFGR3)",
            );
        }
        if offset == reg::AHB1ENR && !value & enable.memories & DCACHE2EN != 0 {
            return refused("clearing RCC_AHB1ENR's DCACHE2EN, which is reserved without DCACHE2");
        }
        if !value & enable.memories & !(BKPSRAMEN | OTGHSPHYEN) != 0 {
            return refused("switching off the clock of an SRAM");
        }
        if offset == reg::AHB1ENR && value & FLASHEN == 0 {
            return refused("switching off the clock of the flash (RCC_AHB1ENR FLASHEN)");
        }
        let gates = enable.gates.iter().map(|&(bit, gate)| (gate, value & bit != 0));
        let gates: Vec<_> = gates.collect();
        let ready = Ready {
            hsi16: kernels::ready(Some(&self.hsi16), now),
            lse: self.backup.lse_sys(now),
            msik: kernels::ready(Some(&self.msik), now),
            hse: kernels::ready(self.hse.oscillator(), now),
            hsi48: kernels::ready(Some(&self.hsi48), now),
            plls,
        };
        self.kernels.open(&gates, &self.ccipr, &ready, cx)?;
        gate::switch(&gates, cx)?;
        enable.value = value;
        if offset == reg::AHB2ENR1 {
            self.has_phy_clock = value & enable.memories & OTGHSPHYEN != 0;
        }
        self.backup_sram_follow(cx);
        Ok(())
    }

    /// Tell the backup SRAM whether it has its clock, and erase it while BDRST
    /// holds the backup domain in reset.
    ///
    /// Section 6.3.1: "BKPSRAM is also erased by hardware in case of a backup
    /// domain reset."
    fn backup_sram_follow(&mut self, cx: &mut BusCx) {
        let Some((base, _)) = self.backup_sram else { return };
        let mut enables = self.enables.iter().filter(|enable| enable.offset == reg::AHB1ENR);
        let clocked = enables.any(|enable| enable.value & BKPSRAMEN != 0);
        if cx.shared::<Shared>().rtc.held {
            ramcfg::ecc::erase(base, cx);
        }
        cx.shared_mut::<Shared>().u5.backup_sram_clocked = clocked;
    }

    /// Write `value`, the bits that `mask` covers, to the register at `offset`.
    fn register_write(
        &mut self,
        offset: u32,
        mask: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CSR => return self.csr_write(mask, value),
            reg::CICR if value & !(READY_FLAGS | CSSF) != 0 => return refused(RESERVED),
            reg::CICR => {
                self.flags_update(cx);
                self.cifr &= !value;
                return Ok(());
            }
            // Read-only, and those that `crate::trustzone::aware` has.
            reg::CIFR | reg::SECCFGR | reg::PRIVCFGR => return Ok(()),
            // Protected.
            reg::BDCR if !cx.shared::<Shared>().dbp => return Ok(()),
            _ => {}
        }
        // A narrow write keeps the other bytes as they read.
        let old = self.register(offset, cx)?;
        let new = old & !mask | value;
        match offset {
            reg::CR => self.cr_write(new, cx),
            reg::ICSCR1 => self.icscr1_write(new, cx),
            reg::ICSCR2 if new & !MSITRIM != 0 => refused(RESERVED),
            reg::ICSCR2 => self.trim(Tree { icscr2: new, is_msi_trimmed: true, ..self.tree }, cx),
            reg::ICSCR3 if new & !(HSITRIM | HSICAL) != 0 => refused(RESERVED),
            reg::ICSCR3 => self.trim(Tree { icscr3: new & HSITRIM, ..self.tree }, cx),
            reg::CFGR1 => self.cfgr1_write(new, cx),
            reg::CFGR2 if new & DPRE != self.dpre() => refused(RESERVED),
            reg::CFGR2 => self.prescalers_write(Tree { cfgr2: new & !DPRE, ..self.tree }, cx),
            reg::CFGR3 => self.prescalers_write(Tree { cfgr3: new, ..self.tree }, cx),
            reg::PLL1CFGR..=reg::PLL3FRACR => {
                let (index, _) = self.pll_at(offset);
                match &PLLS[index] {
                    registers if offset == registers.cfgr => self.pllcfgr_write(index, new, cx),
                    registers if offset == registers.divr => self.plldivr_write(index, new, cx),
                    _ => self.pllfracr_write(index, new, cx),
                }
            }
            reg::CIER => self.cier_write(new, cx),
            reg::BDCR => self.bdcr_write(new, cx),
            reg::CCIPR1 if new & SYSTICKSEL != 0 => {
                refused("SysTick on the LSI or the LSE (RCC_CCIPR1 SYSTICKSEL)")
            }
            reg::SRDAMR if new & !SRDAMR != 0 => refused(RESERVED),
            reg::SRDAMR => {
                self.srdamr = new;
                cx.shared_mut::<Shared>().srdamr = new;
                Ok(())
            }
            _ => {
                if let Some(index) = CCIPR.iter().position(|register| register.0 == offset) {
                    if new & !self.ccipr_bits[index] != 0 {
                        return refused(RESERVED);
                    }
                    if offset == reg::CCIPR2 && new & outputs::RNGSEL == outputs::RNGSEL {
                        return refused(RESERVED);
                    }
                    if offset == reg::CCIPR2 && new & outputs::SAESSEL != 0 && self.shsi.is_none() {
                        return refused("RCC_CCIPR2's SAESSEL on a chip without the SAES");
                    }
                    let mut ccipr = self.ccipr;
                    ccipr[index] = new;
                    outputs::timicsel_check(self.ccipr[0], ccipr[0])?;
                    self.kernels.check(&self.ccipr, &ccipr, cx)?;
                    self.ccipr = ccipr;
                    self.counted_publish(cx.shared_mut::<Shared>());
                    return Ok(());
                }
                if let Some(old) = self.resets.read(offset) {
                    if offset == reg::AHB2RSTR1 {
                        self.otg_reset_check(new & !old, new, cx);
                    }
                    return self.resets.write(offset, new, cx);
                }
                match FIXED.iter().find(|register| register.0 == offset) {
                    Some(&(.., what)) if new != old => refused(what),
                    Some(_) => Ok(()),
                    None => self.write_enable(offset, new, cx),
                }
            }
        }
    }
}

/// The bits of RCC_CCIPR1 to RCC_CCIPR3 that `chip` has.
fn ccipr_bits(chip: &Description) -> [u32; 3] {
    let mut bits = CCIPR.map(|(_, bits)| bits);
    for (_, index, field) in OPTIONAL_CCIPR.iter().filter(|(of, ..)| chip.peripheral(of).is_some())
    {
        bits[*index] |= field;
    }
    bits
}

/// Refuse a byte access to RCC_PLL1FRACR to RCC_PLL3FRACR.
fn fracr_check(offset: u32, size: Size) -> Result<(), PeripheralFault> {
    if size == Size::Byte && PLLS.iter().any(|pll| pll.fracr == offset & !3) {
        return refused("a byte access to RCC_PLLxFRACR, which takes words and half-words");
    }
    Ok(())
}

/// RCC takes words, half-words and bytes, but bytes for the fractional parts of
/// the PLLs (section 11.8).
impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        fracr_check(offset, size)?;
        self.flags_update(cx);
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3, cx)? & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        fracr_check(offset, size)?;
        let (mask, shift) = lanes(offset, size);
        self.register_write(offset & !3, mask, value << shift & mask, cx)?;
        // The write may have started a clock whose flag RCC waits for.
        self.flags_update(cx);
        Ok(())
    }
}

/// The system clock switches when the clock SW asks for becomes ready.
impl Peripheral for Rcc {
    fn poll(&mut self, cx: &mut BusCx) {
        if let Err(fault) = self.hse_check(cx).and_then(|()| self.sw_follow(cx)) {
            cx.fault(fault);
        }
        if let Err(fault) = self.lse_check(cx).and_then(|()| self.outputs_follow(cx)) {
            cx.fault(fault);
        }
        self.hsi48_follow(cx);
        self.peripheral_clocks_follow(cx);
        self.hse.watch(self.tree.cr, self.waker.as_ref(), cx);
        self.backup.lse_watch(self.waker.as_ref(), cx);
        self.pc13.check(self.backup.has_crystal(), self.waker.as_ref(), cx);
        self.flags_update(cx);
        self.failures_signal(cx);
        if self.is_stopped {
            // A DMA may have set another peripheral to work.
            if let Err(fault) = self.kernels.stop_check(&self.ccipr, &self.kept(), cx) {
                cx.fault(fault);
            }
            self.stop_follow(cx);
        } else if self.kernels.lacks(&self.ccipr, &self.clocks(), cx) {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a peripheral that works in Stop mode asking for its kernel clock after it \
                       while that is off (RCC_CR)",
            });
        }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if mode.is_some() {
            self.rtc_hse_check(cx)?;
        }
        match mode {
            Some(_)
                if cx.shared::<Shared>().standby == Some(Reset::Shutdown)
                    && self.backup.has_lsi_on() =>
            {
                refused("Shutdown mode with the LSI on (RCC_BDCR), which stops there")
            }
            // They reset RCC.
            Some(_) if cx.shared::<Shared>().standby.is_some() => Ok(()),
            Some(_) => self.stop(cx),
            None => {
                self.wake(cx);
                Ok(())
            }
        }
    }

    /// The clock ready interrupts, each while a flag of its own is set: those
    /// of the secure ones request RCC_S (table 118).
    // TODO: measure on hardware whether clearing an enable of RCC_CIER
    // withdraws the request of a flag that is set. The model requests the
    // interrupt while any flag is set.
    fn interrupts(&self, _: u64) -> u64 {
        let flags = self.cifr & !CSSF;
        let secure = flags & self.secure_flags;
        let requests = [flags & !secure, secure].into_iter().zip(self.irqs);
        requests.filter(|(flags, _)| *flags != 0).fold(0, |lines, (_, irq)| lines | 1 << irq)
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// The registers go back to their reset values, but for the reset flags,
    /// and RCC_CR's HSEBYP and HSEEXT, which "are cleared upon power-on reset"
    /// alone (section 11.8.1), and the backup domain. Standby keeps RCC_CSR.
    /// The clock tree and the gates are shared, and the chip puts those back
    /// itself.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if matches!(cause, Reset::PowerOn | Reset::Shutdown) {
            self.csr = 0;
        }
        if cause == Reset::PowerOn {
            self.backup.power_on(cx.clock.time_of_edge(cx.cycle));
        }
        self.backup.resume(cx.shared_mut::<Shared>());
        lsco_pin_give(self.backup.lsco() & LSCOEN != 0, cx);
        self.lsco_output.iter_mut().for_each(Output::wait_forget);
        self.mco = 0;
        self.mco_output.reset(cx);
        if cause != Reset::Standby {
            self.csr = self.csr & RESET_FLAGS | CSR_RESET | flags(cause);
        }
        // Section 11.3.1 has Standby and Shutdown end by a power reset.
        let off = matches!(cause, Reset::PowerOn | Reset::Standby | Reset::Shutdown);
        let kept = if off { 0 } else { self.tree.cr & CR_POWER_ON };
        self.tree = Tree { cr: CR_RESET | kept, ..Tree::RESET };
        self.left.clear();
        (self.sw, self.stop_wake_up, self.is_stopped) = (MSIS, 0, false);
        let ranges = [self.csr >> 12 & 0b1111, self.csr >> 8 & 0b1111];
        [self.msis, self.msik] = ranges.map(|range| self.msi.running(range, Time::ZERO));
        self.hsi16 = self.hsi16_off();
        for clock in [&mut self.hsi48].into_iter().chain(&mut self.shsi) {
            clock.halt();
        }
        self.hse = Hse::default();
        self.plls = [(); 3].map(|()| pll_off(Time::ZERO));
        (self.cier, self.cifr) = (0, 0);
        // The chip has forgotten RCC's waits.
        (self.flagged, self.flag_wait) = ([None; FLAGS.len()], None);
        (self.ccipr, self.srdamr) = ([0; 3], 0);
        self.failures_signal(cx);
        self.counted_publish(cx.shared_mut::<Shared>());
        Kernels::reset(cx);
        self.reset_enables();
        self.backup_sram_follow(cx);
        self.resets.reset();
        // The chip has put its clock back to range 4.
        self.switch(Tree { first_ranges: ranges, ..self.tree }, cx)
    }
}

#[cfg(test)]
mod backup_tests;
#[cfg(test)]
mod css_tests;
#[cfg(test)]
pub mod hse_tests;
#[cfg(test)]
mod lse_css_tests;
#[cfg(test)]
pub mod msi_tests;
#[cfg(test)]
mod pc13_tests;
#[cfg(test)]
pub mod pll_tests;
#[cfg(test)]
pub mod tests;
#[cfg(test)]
mod trim_tests;
