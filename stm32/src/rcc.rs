//! Reset and clock control, as on the STM32C0 and the STM32G0.
//!
//! RM0490 rev 6 section 6 has the C0's, RM0444 rev 6 section 5 the G0's.
//! Where they differ, a table of each family's says how. The text below
//! cites RM0490, and RM0444 where the G0 differs.
//!
//! The system clock after reset is HSISYS: the HSI oscillator divided by
//! HSIDIV (RCC_CR). On the C0 that is the 48 MHz HSI48, divided by 4 after
//! reset. On the G0 it is the 16 MHz HSI16, divided by 1 (RM0444 section
//! 5.4.1).
//!
//! The G0 has a PLL too, from HSI16 or the HSE, whose output PLLRCLK can be
//! the system clock (RM0444 sections 5.2.4 and 5.4.4): see the `pll` module
//! for its limits, which RCC checks as the PLL starts and as an output is
//! enabled, in the voltage range of the moment.
//! RCC_CFGR's SW asks for a system clock, and SWS shows the one in use,
//! which follows SW once the clock asked for is ready (RM0444 section
//! 5.2.7).
//!
//! HCLK is SYSCLK divided by the AHB
//! prescaler and PCLK is HCLK divided by the APB prescaler (RCC_CFGR).
//! HCLK is the chip's clock, which the core and every peripheral count,
//! so changing HSIDIV or the AHB prescaler changes its frequency, from the
//! edge at which the write takes effect. See [`crate::clocks`] for PCLK,
//! and for what the flash wait states allow.
// TODO: on hardware, how many cycles pass before a new HSIDIV or
// prescaler takes effect, and the wait states on RCC_CFGR accesses while
// it does ("between zero and 15 wait states upon updating APB or AHB
// prescaler values"). The model switches at once, without wait states.
//!
//! Stop mode stops the HSI and the HSE, and clears HSEON. HSISYS is the system
//! clock from then on, at the HSIDIV of before, with SW and SWS at 0 and
//! HSION set (sections 6.3, 6.4.1 and 6.4.3, and table 29). The model
//! switches as the chip goes into Stop mode, where HCLK is stopped anyway. A
//! clock ready interrupt does not wake the chip, so one that is still to
//! come refuses Stop mode. So does HSIKERON, which keeps the HSI running,
//! as DS13867 rev 4 table 36 gives no wake-up time with it.
//!
//! On the G0, Stop mode also stops the PLL and clears PLLON (RM0444 rev 6
//! section 5.4.1). ES0418 rev 6 section 2.2.6, on every revision of the G071:
//! with HSIDIV other than 000 the chip "fails to enter Stop mode when SYSCLK is
//! set to HSE clock", which the model refuses. Peripherals that request HSI16
//! then fail to wake the chip too, but the model refuses Stop mode with any on
//! HSI16.
// TODO: measure on hardware: whether erratum 2.2.6 also holds with the PLL on
// the HSE as SYSCLK (the model: no, as it names the HSE clock only).
//!
//! The peripheral clock enable registers switch the clock gates of the
//! peripherals, from [`Description::gates`] (see [`crate::gate`]). On the
//! G071's revision B, TIM16's and TIM17's run their timers at SYSCLK, which
//! RCC keeps up as SYSCLK and the AHB prescaler change: see [`crate::timer`].
//! TIM1's and TIM15's run them at TIMPCLK or PLLQCLK, as RCC_CCIPR's TIM1SEL
//! and TIM15SEL select (section 5.2.13). PLLQCLK may clock them only "if PCLK
//! is derived from PLLRCLK, and PLLQCLK frequency is an integer multiplication
//! by 2 or more of the PCLK frequency": while one runs from it, a write that
//! would break that is refused, as are Stop mode, which stops the PLL, and a
//! change of the selection while the timer counts.
//!
//! RCC_CSR2 has the reset flags, which tell firmware what caused the last
//! reset, and which only a power reset clears (section 6.4.23), on the G0 but
//! for leaving Standby, as a revision B STM32G071 on a NUCLEO-G071RB keeps
//! them. The resets the model has set PWRRSTF, PINRSTF, SFTRSTF, IWDGRSTF and
//! WWDGRSTF, though the window watchdog itself is not modelled. The low-power
//! mode security reset and the option byte loader reset are not modelled, so
//! their flags stay clear. RCC_CSR2 also switches the LSI on and off, and tells
//! when it is ready: see [`crate::lsi`].
// TODO: on hardware, what RMVF reads after it is written, and the wait
// states on successive accesses to RCC_CSR2 ("Up to three wait states are
// inserted"). The model reads RMVF back as written, as the register map has
// it read-write, and inserts no wait states.
//!
//! On the G0, RCC_CSR2 is RCC_CSR, RCC_CSR1 is RCC_BDCR and RTCRST is BDRST,
//! with the same bits, but for LSEDRV, which has two (RM0444 sections 5.4.23
//! and 5.4.24). RCC_BDCR takes writes only while PWR_CR1's DBP allows them,
//! and ignores them otherwise (section 5.4.23): see [`Shared::dbp`].
//!
//! RCC_CSR1 selects and enables the RTC's clock, RTCCLK, and resets the RTC
//! domain: the LSE oscillator, the RTC and RCC_CSR1 (section 6.1.3). Only a
//! power-on reset or RTCRST resets the domain, and with the LSI as RTCCLK
//! the RTC "remains clocked and functional under system reset" (section
//! 6.2.10). So RCC_CSR1 is kept across other resets, and so is the LSI
//! while the RTC asks for it (section 6.4.23: LSIRDY "can be set even if
//! LSION = 0 if the LSI is requested [...] by the RTC"). RCC puts both back
//! into what the peripherals share, which a reset puts back to power-on.
//! The RTC sees its clock and its domain's resets in [`RtcDomain`]. RTCSEL
//! is kept once set, until the domain is reset (section 6.4.22). The C0
//! faults on a write that changes it. A revision B STM32G071 on a
//! NUCLEO-G071RB ignores the change and takes the rest of the write.
//!
//! RCC_CSR1's LSEON runs the LSE from the crystal on its pins, and LSERDY
//! tells when it is ready: see [`crate::crystal`]. The LSE is in the RTC
//! domain, so it runs on through other resets. LSEDRV is kept, and may not
//! be raised while LSEON is set (section 6.2.4).
//!
//! On the C0, clearing LSEON stops the LSE, and LSERDY drops 6 LSE cycles
//! later, as RM0490 section 6.4.22 has it. A revision B STM32G071 on a
//! NUCLEO-G071RB samples LSEON every second LSE cycle, counted from LSERDY's
//! rise, and so does the model of the G0. A clear that a sample sees stops
//! the LSE, and LSERDY drops 4 LSE cycles later, 5 to 6 after the clear where
//! RM0444 section 5.4.23 gives 6. LSEON set again before that sample changes
//! nothing, and set again after it, while LSERDY is still set, starts the LSE
//! as LSERDY drops.
//!
//! RCC_CR's HSEON runs the HSE from the crystal on its pins, or with HSEBYP
//! from a clock on one of them, and HSERDY tells when it is ready: see
//! [`crate::crystal`] and [`crate::bypass`]. It can be the system clock,
//! and on the G0 the PLL's input, and HSEON may not be cleared while it is
//! either. The PLL locks tLOCK after PLLON, or after HSERDY if that is
//! later. RM0444 table 36 limits the HSE to 16 MHz in range 2.
//!
//! HSION stays set while the HSI clocks SYSCLK, directly or through the
//! PLL. Otherwise clearing it stops the oscillator: HSIRDY drops six of its
//! cycles later, and rises again tsu after HSION is set. A switch back to
//! HSISYS waits for it.
//!
//! RCC_CCIPR's USART1SEL, I2C1SEL and on the G0 USART2SEL select PCLK, SYSCLK
//! or the HSI as kernel clock: HSIKER, HSI48 divided by HSIKERDIV, on the C0
//! (sections 6.4.1 and 6.4.20), and HSI16 on the G0 (RM0444 section 5.4.21).
//! A peripheral on the HSI may be clocked in RCC only while HSION and HSIRDY
//! are set, and while it is, HSION may not be cleared, HSIKERDIV not changed
//! and Stop mode not entered, in which the peripheral may request the HSI.
//! The HSI's edges are taken to fall on HCLK's edge as the peripheral's clock
//! is enabled.
//!
//! USART1SEL and USART2SEL select the LSE too. A USART on it may be clocked
//! only while LSEON and LSERDY are set, and while it is, LSEON may not be
//! cleared and Stop mode not entered, in which the LSE runs on.
//!
//! The LSI and the LSE can be the system clock too. While one is, it runs
//! whatever else asks for it, and LSION or LSEON may not be cleared.
//!
//! RCC_ICSCR's HSICAL differs from chip to chip (section 6.4.2), and the model
//! reads it as 0. HSITRIM can only be written with its reset value, at which
//! the HSI has the frequency of the datasheet.
// TODO: read HSICAL on a C031 and a G071.
//!
//! RCC_CIER enables the clock ready interrupts: a flag in RCC_CIFR rises
//! when its clock becomes ready while its enable is set, and RCC requests
//! its interrupt while a flag is set, the enable cleared since or not, as a
//! revision B STM32G071 on a NUCLEO-G071RB does. RCC_CICR clears them.
//!
//! RCC_CFGR puts clocks out on the pins MCO and MCO2: see [`outputs`].
//! RCC_CSR1 puts the LSI or the LSE out on LSCO: see the `lsco` module.
//!
//! Not modelled, and a fault: trimming the HSI, the LSE's bypass, the HSE or
//! the LSE without a crystal that it takes on its pins or a clock for a
//! bypassed HSE, setting HSEON or HSION again before HSERDY or HSIRDY drops,
//! the PLL running from HSI16 with HSION clear, PLLRCLK as the system clock
//! with PLLREN clear, the clock security system, RTCCLK from HSE/32, setting
//! LSEON again before LSERDY drops on the C0, an RTC domain reset while the LSE
//! runs or LSERDY is set, a write to RCC_CSR1's RTC bits while RTCRST holds the
//! domain in reset, an LPUART1 or LPTIM kernel clock other than PCLK, an HCLK
//! or HSIKER that is not a whole number of hertz (such as HSIDIV × AHB
//! prescaler above 1024), reserved values, and every register not mentioned
//! here. The kernel clock selections of I2S1, CEC and the ADC are kept, for
//! when those have models.

use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::sim::{Rate, Time};

use crate::bypass::{self, Bypass};
use crate::crystal::{self, LSE_HZ};
use crate::gate::{self, Gate};
use crate::hsi::Hsi;
use crate::mco::{self, Output, Traits};
use crate::oscillator::{Oscillator, Requester};
use crate::peripheral_reset::{AHBRSTR, APBRSTR1, APBRSTR2, IOPRSTR, PeripheralResets};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

const CR: u32 = 0x00;
const ICSCR: u32 = 0x04;
const CFGR: u32 = 0x08;
const CIER: u32 = 0x18;
const CIFR: u32 = 0x1C;
const CICR: u32 = 0x20;
/// The G0's, RM0444 rev 6 section 5.4.4.
const PLLCFGR: u32 = 0x0C;
const CCIPR: u32 = 0x54;
const CSR1: u32 = 0x5C;
const CSR2: u32 = 0x60;

// RCC_CR (RM0490 rev 6 section 6.4.1).
const HSIKERDIV: u32 = 0b111 << 5;
const HSION: u32 = 1 << 8;
const HSIKERON: u32 = 1 << 9;
const HSIRDY: u32 = 1 << 10;
const HSIDIV: u32 = 0b111 << 11;
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
const HSEBYP: u32 = 1 << 18;

/// fHSE_ext, the clock that a bypassed HSE takes: DS12232 rev 5 and DS13867
/// rev 4, table 37, which give no lowest one.
const BYPASS_HZ: RangeInclusive<u64> = 0..=48_000_000;
const CSSON: u32 = 1 << 19;
/// RM0444 rev 6 section 5.4.1.
const PLLON: u32 = 1 << 24;
const PLLRDY: u32 = 1 << 25;

/// How long PLLRDY stays set after PLLON is cleared, while the PLL stops.
///
/// RM0444 rev 6 section 5.2.4 has firmware "wait until PLLRDY is cleared"
/// before it changes the PLL, and no document says how long that takes. On a
/// revision B STM32G071 on a NUCLEO-G071RB, with the PLL fed by HSI16,
/// PLLRDY still reads set 125 ns after the store that clears PLLON, and clear
/// at 187.5 ns, at HCLK of 16 MHz. A write of RCC_PLLCFGR's configuration
/// 125 ns after that store is ignored, and one at 187.5 ns taken, at any HCLK
/// from 1 to 16 MHz: the window is a time, not HCLK cycles (ENG-1147,
/// 2026-12-22). Whether it is 3 cycles of HSI16 or a fixed time, a PLL fed by
/// the HSE would tell. The board feeds OSC_IN no clock.
const PLL_STOP: Time = Time::from_ps(187_500);

// RCC_CFGR (RM0490 rev 6 section 6.4.3).
const SW: u32 = 0b111;
const SWS: u32 = 0b111 << 3;
/// SW's and SWS's value for HSISYS, and on the G0 for PLLRCLK (RM0444 rev 6
/// section 5.4.3).
const SW_HSISYS: u32 = 0b000;
/// SW's and SWS's value for the HSE.
const SW_HSE: u32 = 0b001;
const SW_PLLRCLK: u32 = 0b010;
/// SW's and SWS's values for the LSI and the LSE.
const SW_LSI: u32 = 0b011;
const SW_LSE: u32 = 0b100;
const HPRE: u32 = 0b1111 << 8;
const PPRE: u32 = 0b111 << 12;
const CFGR_BITS: u32 = SW | SWS | HPRE | PPRE;

// RCC_CIER, RCC_CIFR and RCC_CICR share their bits (RM0490 rev 6 sections
// 6.4.5 to 6.4.7, RM0444 rev 6 sections 5.4.6 to 5.4.8).
const LSIRDYF: u32 = 1 << 0;
const LSERDYF: u32 = 1 << 1;
const HSIRDYF: u32 = 1 << 3;
const HSERDYF: u32 = 1 << 4;
/// The G0's.
const PLLRDYF: u32 = 1 << 5;
/// RCC_CICR's CSSC and LSECSSC, which clear flags that the model never sets.
const CSS_CLEARS: u32 = 0b11 << 8;

// RCC_CCIPR (RM0490 rev 6 section 6.4.20, RM0444 rev 6 section 5.4.21).
const USART1SEL: u32 = 0b11;
const USART2SEL: u32 = 0b11 << 2;
const CECSEL: u32 = 1 << 6;
const LPUART1SEL: u32 = 0b11 << 10;
const I2C1SEL: u32 = 0b11 << 12;
const I2S1SEL: u32 = 0b11 << 14;
const LPTIM1SEL: u32 = 0b11 << 18;
const LPTIM2SEL: u32 = 0b11 << 20;
const TIM1SEL: u32 = 1 << 22;
const TIM15SEL: u32 = 1 << 24;
const ADCSEL: u32 = 0b11 << 30;

// RCC_CSR1 (RM0490 rev 6 section 6.4.22).
const LSEON: u32 = 1 << 0;
const LSERDY: u32 = 1 << 1;
const LSEBYP: u32 = 1 << 2;
/// LSEDRV on the C0. The G0's has two bits, [`Layout::lsedrv`].
const LSEDRV: u32 = 1 << 3;
const LSECSSON: u32 = 1 << 5;
const LSECSSD: u32 = 1 << 6;
const RTCSEL: u32 = 0b11 << 8;
const RTCSEL_LSE: u32 = 0b01 << 8;
const RTCSEL_LSI: u32 = 0b10 << 8;
const RTCEN: u32 = 1 << 15;
const RTCRST: u32 = 1 << 16;
const LSCOEN: u32 = 1 << 24;
const LSCOSEL: u32 = 1 << 25;
/// RCC_CSR1's bits but LSEDRV.
const CSR1_BITS: u32 =
    LSEON | LSERDY | LSEBYP | LSECSSON | LSECSSD | RTCSEL | RTCEN | RTCRST | LSCOEN | LSCOSEL;

// RCC_CSR2 (RM0490 rev 6 section 6.4.23).
const LSION: u32 = 1 << 0;
const LSIRDY: u32 = 1 << 1;
const RMVF: u32 = 1 << 23;
const OBLRSTF: u32 = 1 << 25;
pub(crate) const PINRSTF: u32 = 1 << 26;
pub(crate) const PWRRSTF: u32 = 1 << 27;
const SFTRSTF: u32 = 1 << 28;
pub(crate) const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;
/// The reset flags, LPWRRSTF to OBLRSTF.
const RESET_FLAGS: u32 = 0b111_1111 << 25;
const CSR2_BITS: u32 = RESET_FLAGS | RMVF | LSIRDY | LSION;

const RESERVED: PeripheralFault =
    PeripheralFault::Unmodelled { what: "setting a reserved bit in an RCC register" };

/// RCC_ICSCR's HSITRIM. Section 6.4.2.
const HSITRIM: u32 = 0x7F << 8;
/// RCC_ICSCR after reset, with HSICAL at 0.
const ICSCR_RESET: u32 = 0x4000;

/// A kernel clock selection in RCC_CCIPR, and the values of it that are
/// refused.
struct Selection {
    field: u32,
    refused: &'static [u32],
    what: &'static str,
}

/// The refusal of an I2S1 kernel clock other than SYSCLK, whose cycles the SPI
/// counts as HCLK's.
const I2S1_KERNEL: &str = "an I2S1 kernel clock other than SYSCLK (RCC_CCIPR I2S1SEL)";

/// What "a reserved kernel clock selection" refuses.
const RESERVED_SELECTION: &str = "a reserved kernel clock selection in RCC_CCIPR";

/// Whose registers a refusal names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Series {
    C0,
    G0,
}

/// How a family's RCC differs from the others'.
struct Layout {
    series: Series,
    /// RCC_CR after a power-on reset.
    cr_reset: u32,
    /// RCC_CR's bits, of those that exist on the chips of the family.
    cr_bits: u32,
    /// RCC_CR's bits that the model keeps as written.
    cr_kept: u32,
    /// The bits of RCC_CFGR's clock output fields.
    mco: u32,
    /// The signals of the clock outputs.
    outputs: &'static [&'static str],
    /// RCC_CCIPR's bits.
    ccipr_bits: u32,
    /// The selections of RCC_CCIPR that are refused: kernel clocks other
    /// than PCLK for peripherals with models, which count PCLK, and the
    /// reserved values. The other selections are kept, for when their
    /// peripherals have models.
    ccipr: &'static [Selection],
    /// RCC_CSR1's LSEDRV.
    lsedrv: u32,
    /// RCC_CSR1 takes writes only while [`Shared::dbp`] is set.
    dbp: bool,
    /// The RTC domain, with RCC_CSR1 and the LSE, keeps its supply in Standby
    /// and Shutdown.
    rtc_in_standby: bool,
    /// The reset flags keep their supply in Standby.
    flags_in_standby: bool,
    /// RCC samples LSEON every second LSE cycle, counted from LSERDY's rise,
    /// and LSERDY drops 4 LSE cycles after the sample that sees it clear.
    /// Otherwise the LSE stops as LSEON clears, and LSERDY drops 6 LSE cycles
    /// later.
    lseon_sampled: bool,
    /// The peripherals whose kernel clock RCC_CCIPR selects and the model
    /// takes, each in an oscillator domain.
    kernels: &'static [KernelSelection],
    /// The family has the PLL.
    pll: bool,
    /// What MCO and MCO2 do where the manuals leave it open. With a level
    /// nobody knows for no clock, an output of a clock that is off is refused.
    output_traits: Traits,
    /// What LSCO does, as for [`Layout::output_traits`].
    lsco_traits: Traits,
    /// LSCO stays low after a change to the LSI until the LSI's second rising
    /// edge.
    lsco_waits_for_the_lsi: bool,
    /// The clock ready interrupts, in RCC_CIER's bits.
    ready_interrupts: u32,
}

/// A kernel clock of a peripheral, as RCC_CCIPR selects it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kernel {
    /// PCLK, or TIMPCLK for a timer.
    Pclk,
    Sysclk,
    Pllq,
    /// HSI16 on the G0, and HSIKER, HSI48 divided by HSIKERDIV, on the C0.
    Hsi,
    Lse,
}

/// A peripheral whose kernel clock RCC_CCIPR selects: its name, its field,
/// and the clock of each value of the field that [`Layout::ccipr`] does not
/// refuse.
#[derive(Clone, Copy, Debug)]
struct KernelSelection {
    peripheral: &'static str,
    field: u32,
    clocks: &'static [Kernel],
    /// Whether the selection may change while RCC clocks the peripheral, as
    /// long as it does not run. A USART and an I2C take their kernel clock
    /// as they are enabled, so that their selection may change only while
    /// their clock is off.
    while_clocked: bool,
}

/// USART1's kernel clocks, PCLK, SYSCLK, the HSI and the LSE: RM0490 rev 6
/// section 6.4.20, RM0444 rev 6 section 5.4.21.
const USART1_KERNEL: KernelSelection = KernelSelection {
    peripheral: "USART1",
    field: USART1SEL,
    clocks: &[Kernel::Pclk, Kernel::Sysclk, Kernel::Hsi, Kernel::Lse],
    while_clocked: false,
};

/// I2C1's, as for [`USART1_KERNEL`], whose fourth is reserved.
const I2C1_KERNEL: KernelSelection = KernelSelection {
    peripheral: "I2C1",
    field: I2C1SEL,
    clocks: &[Kernel::Pclk, Kernel::Sysclk, Kernel::Hsi],
    while_clocked: false,
};

/// RM0490 rev 6 sections 6.4.1, 6.4.3 and 6.4.20 to 6.4.22, for the C031.
const C0: Layout = Layout {
    series: Series::C0,
    // HSI48 on and ready, HSIDIV = 4, HSIKERDIV = 3.
    cr_reset: 0x0000_1540,
    // SYSDIV and the HSIUSB48 bits are reserved on the C031.
    cr_bits: HSIKERDIV | HSION | HSIKERON | HSIRDY | HSIDIV | HSEON | HSERDY | HSEBYP | CSSON,
    cr_kept: HSIKERDIV | HSIKERON | HSIDIV | HSEON | HSEBYP,
    // MCOPRE, MCOSEL, MCO2PRE and MCO2SEL, whose highest bits are reserved on
    // the C031.
    mco: 0x7777_0000,
    outputs: &[mco::MCO, mco::MCO2],
    // FDCAN1SEL is reserved on the C031.
    ccipr_bits: USART1SEL | I2C1SEL | I2S1SEL | ADCSEL,
    ccipr: &[
        // "Reserved".
        Selection { field: I2C1SEL, refused: &[0b11], what: RESERVED_SELECTION },
        Selection { field: ADCSEL, refused: &[0b01, 0b11], what: RESERVED_SELECTION },
        Selection { field: I2S1SEL, refused: &[0b01], what: RESERVED_SELECTION },
        Selection { field: I2S1SEL, refused: &[0b10, 0b11], what: I2S1_KERNEL },
    ],
    lsedrv: LSEDRV,
    dbp: false,
    rtc_in_standby: false,
    flags_in_standby: false,
    lseon_sampled: false,
    kernels: &[USART1_KERNEL, I2C1_KERNEL],
    pll: false,
    // RM0490 rev 6 section 6.4.3 warns of truncated cycles as MCO changes.
    output_traits: Traits { idle: Drive::Unknown, at_once: true },
    lsco_traits: Traits::UNMEASURED,
    lsco_waits_for_the_lsi: false,
    // HSIUSB48RDYIE is on the C071 only.
    ready_interrupts: LSIRDYF | LSERDYF | HSIRDYF | HSERDYF,
};

/// RM0444 rev 6 sections 5.4.1, 5.4.3, 5.4.21 and 5.4.23, for the G071.
const G0: Layout = Layout {
    series: Series::G0,
    // HSI16 on and ready, HSIDIV = 1.
    cr_reset: 0x0000_0500,
    // HSI48ON and HSI48RDY are reserved on chips without the HSI48, which
    // table 1 gives only the G0B1 and G0C1.
    cr_bits: HSION | HSIKERON | HSIRDY | HSIDIV | HSEON | HSERDY | HSEBYP | CSSON | PLLON | PLLRDY,
    cr_kept: HSIKERON | HSIDIV | HSEON | HSEBYP,
    // MCOPRE and MCOSEL. MCOPRE[3], MCO2PRE and MCO2SEL are on the G0B1
    // and G0C1 only.
    mco: 0x7F00_0000,
    outputs: &[mco::MCO],
    // RNGDIV and RNGSEL are on chips with an RNG, LPUART2SEL and USART3SEL
    // on chips whose LPUART2 and USART3 have kernel clocks: table 1 and
    // section 33.4 give the G071 none of them.
    ccipr_bits: USART1SEL
        | USART2SEL
        | CECSEL
        | LPUART1SEL
        | I2C1SEL
        | I2S1SEL
        | LPTIM1SEL
        | LPTIM2SEL
        | TIM1SEL
        | TIM15SEL
        | ADCSEL,
    ccipr: &[
        Selection {
            field: LPUART1SEL,
            refused: &[0b01, 0b10, 0b11],
            what: "an LPUART1 kernel clock other than PCLK (RCC_CCIPR LPUART1SEL)",
        },
        Selection {
            field: LPTIM1SEL,
            refused: &[0b01, 0b10, 0b11],
            what: "an LPTIM1 kernel clock other than PCLK (RCC_CCIPR LPTIM1SEL)",
        },
        Selection {
            field: LPTIM2SEL,
            refused: &[0b01, 0b10, 0b11],
            what: "an LPTIM2 kernel clock other than PCLK (RCC_CCIPR LPTIM2SEL)",
        },
        // "Reserved". I2C2I2S1SEL's 11 is I2S_CKIN on chips whose I2S1 it
        // selects for.
        Selection { field: I2C1SEL, refused: &[0b11], what: RESERVED_SELECTION },
        Selection { field: ADCSEL, refused: &[0b11], what: RESERVED_SELECTION },
        Selection { field: I2S1SEL, refused: &[0b01, 0b10, 0b11], what: I2S1_KERNEL },
    ],
    lsedrv: 0b11 << 3,
    dbp: true,
    rtc_in_standby: true,
    // As a revision B STM32G071 on a NUCLEO-G071RB keeps them: see flags.
    flags_in_standby: true,
    // As a revision B STM32G071 on a NUCLEO-G071RB does.
    lseon_sampled: true,
    kernels: &[
        USART1_KERNEL,
        KernelSelection { peripheral: "USART2", field: USART2SEL, ..USART1_KERNEL },
        I2C1_KERNEL,
        KernelSelection {
            peripheral: "TIM1",
            field: TIM1SEL,
            clocks: &[Kernel::Pclk, Kernel::Pllq],
            while_clocked: true,
        },
        KernelSelection {
            peripheral: "TIM15",
            field: TIM15SEL,
            clocks: &[Kernel::Pclk, Kernel::Pllq],
            while_clocked: true,
        },
    ],
    pll: true,
    // As a revision B STM32G071 on a NUCLEO-G071RB has them: see crate::mco
    // and the lsco module.
    output_traits: MEASURED,
    lsco_traits: MEASURED,
    lsco_waits_for_the_lsi: true,
    // HSI48RDYIE is on chips with the HSI48, the G0B1 and G0C1.
    ready_interrupts: LSIRDYF | LSERDYF | HSIRDYF | HSERDYF | PLLRDYF,
};

/// HSIDIV's division factor.
fn hsidiv(cr: u32) -> u64 {
    1 << ((cr & HSIDIV) >> 11)
}

/// The AHB prescaler's division factor.
fn hpre(cfgr: u32) -> u64 {
    match (cfgr & HPRE) >> 8 {
        0..=7 => 1,
        n @ 8..=11 => 1 << (n - 7),
        n => 1 << (n - 6),
    }
}

/// The kernel clock that `ccipr` selects for the peripheral of `selection`.
fn kernel_of(ccipr: u32, selection: &KernelSelection) -> Kernel {
    let value = (ccipr & selection.field) >> selection.field.trailing_zeros();
    selection.clocks[value as usize]
}

/// HSIKERDIV's division factor.
fn hsikerdiv(cr: u32) -> u64 {
    u64::from((cr & HSIKERDIV) >> 5) + 1
}

/// The APB prescaler's division factor.
fn ppre(cfgr: u32) -> u64 {
    match (cfgr & PPRE) >> 12 {
        0..=3 => 1,
        n => 1 << (n - 3),
    }
}

/// HCLK's rate, from SYSCLK at `numerator / denominator`.
fn hclk((numerator, denominator): (Rate, u64), cfgr: u32) -> Result<Rate, PeripheralFault> {
    let divider = denominator * hpre(cfgr);
    if !numerator.nominal_hz.is_multiple_of(divider) {
        return Err(PeripheralFault::Unmodelled {
            what: "an HCLK frequency that is not a whole number of hertz",
        });
    }
    Ok(numerator.derived(numerator.nominal_hz / divider))
}

/// The signal that changes its level when RTCRST resets the RTC domain, for the
/// peripherals in it.
pub const RTC_DOMAIN_RESET: &str = "RCC_RTC_DOMAIN_RESET";

/// The RTC's clock, RTCCLK, as RCC_CSR1's RTCSEL selects it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RtcClock {
    Lsi,
    Lse,
    /// The HSE, divided by a number that depends on the family.
    Hse,
}

/// The RTC domain as RCC_CSR1 sets it, in what an STM32's peripherals
/// share.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RtcDomain {
    /// The clock RTCSEL selects, if it selects one.
    pub source: Option<RtcClock>,
    /// RTCEN: the clock reaches the RTC.
    pub enabled: bool,
    /// When RTCEN was last set.
    pub enabled_at: Time,
    /// RTCRST holds the domain in reset.
    pub held: bool,
    /// When the domain was last reset, by RTCRST or at power-on.
    pub reset_at: Time,
}

/// A peripheral clock enable register and the gates behind its bits.
struct Enable {
    offset: u32,
    value: u32,
    /// The value after reset.
    reset: u32,
    /// The bits that exist on this chip.
    mask: u32,
    gates: Vec<(u8, String, Gate)>,
}

pub struct Rcc {
    base: u32,
    names: Names,
    layout: &'static Layout,
    /// The oscillator that HSIDIV divides.
    hsi: Hsi,
    /// The bits software sets; HSION always reads 1.
    cr: u32,
    /// HPRE, PPRE and the clock outputs' fields.
    cfgr: u32,
    /// How often SYSCLK has changed.
    sysclk_changes: u32,
    outputs: Vec<Output>,
    /// The nets of [`outputs::TIMER_CLOCKS`].
    timer_clocks: Vec<Output>,
    /// LSCO, once RCC has been polled.
    lsco: Option<Output>,
    /// When LSCOSEL last changed from the LSE to the LSI with LSCO on, while it
    /// selects the LSI, for [`Layout::lsco_waits_for_the_lsi`].
    lsco_to_lsi: Option<Time>,
    /// RCC_CFGR's SW: the system clock asked for.
    sw: u32,
    /// The system clock, which SWS shows. It follows SW once the clock SW
    /// asks for is ready.
    sws: u32,
    /// RCC_PLLCFGR, on the G0.
    pllcfgr: u32,
    /// When PLLON was set, while it is.
    pll_since: Option<Time>,
    /// Until when PLLRDY stays set after PLLON was cleared: see [`PLL_STOP`].
    pll_ready_until: Time,
    /// tLOCK, the PLL's lock time, if the chip has a PLL.
    pll_lock: Option<Time>,
    /// The chip's waker, for a switch of the system clock that waits.
    waker: Option<Waker>,
    /// The HSE, once HSEON was set, with the crystal or the clock found then. A
    /// system reset stops it.
    hse: Option<Oscillator>,
    /// The clock on its pin, if it was switched on with HSEBYP set.
    bypass: Option<Bypass>,
    /// When the HSI is ready, while HSION is set.
    hsi_ready_at: Option<Time>,
    /// Until when HSIRDY stays set after HSION was last cleared.
    hsi_ready_until: Time,
    /// The interrupt line.
    irq: u32,
    cier: u32,
    cifr: u32,
    /// When each bit of RCC_CIER was last set, by bit.
    enabled_at: [Time; 6],
    /// The time each clock was last ready at that set its flag, by bit, so
    /// that clearing the flag does not set it again.
    flagged: [Option<Time>; 6],
    /// The cycle RCC waits for to set the next flag, if it waits.
    flag_wait: Option<u64>,
    ccipr: u32,
    /// The gates of the peripherals of [`Layout::kernels`], with their
    /// selections.
    kernels: Vec<(Gate, KernelSelection)>,
    /// RCC_CSR2's reset flags, RMVF and LSION. LSIRDY is the LSI's.
    csr2: u32,
    /// RCC_CSR1 but its read-only bits. LSERDY is the LSE's, and LSECSSD
    /// reads 0.
    csr1: u32,
    /// The LSE, once LSEON was set, with the crystal found then. RCC puts it
    /// back into what the peripherals share after a system reset.
    lse: Option<Oscillator>,
    /// When the sample comes that sees LSEON clear, and stops the LSE, with
    /// [`Layout::lseon_sampled`].
    lse_release: Option<Time>,
    /// The LSI's frequency on this chip.
    lsi_hz: u64,
    /// When the RTC domain was last reset.
    rtc_reset_at: Time,
    /// The driver of [`RTC_DOMAIN_RESET`], once `add` has made it, and whether
    /// it drives it high.
    rtc_reset: Option<(DriverId, bool)>,
    /// When RTCEN was last set.
    rtc_enabled_at: Time,
    /// When the LSI started, while the RTC asks for it.
    lsi_since: Option<Time>,
    /// When the LSI started, while LSION asks for it.
    lsion_since: Option<Time>,
    /// LSION keeps the LSI on through Standby, until PWR wakes the chip.
    lsion_in_standby: bool,
    enables: Vec<Enable>,
    resets: PeripheralResets,
}

/// The registers of the clock tree on the C0. The enable registers are the
/// gates'.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: CR, reset: Some(C0.cr_reset) },
    ModelledRegister { name: "ICSCR", offset: ICSCR, reset: Some(ICSCR_RESET) },
    ModelledRegister { name: "CFGR", offset: CFGR, reset: Some(0) },
    ModelledRegister { name: "CIER", offset: CIER, reset: Some(0) },
    ModelledRegister { name: "CIFR", offset: CIFR, reset: Some(0) },
    ModelledRegister { name: "CICR", offset: CICR, reset: Some(0) },
    ModelledRegister { name: "IOPRSTR", offset: IOPRSTR, reset: Some(0) },
    ModelledRegister { name: "AHBRSTR", offset: AHBRSTR, reset: Some(0) },
    ModelledRegister { name: "APBRSTR1", offset: APBRSTR1, reset: Some(0) },
    ModelledRegister { name: "APBRSTR2", offset: APBRSTR2, reset: Some(0) },
    ModelledRegister { name: "CCIPR", offset: CCIPR, reset: Some(0) },
    ModelledRegister { name: "CSR1", offset: CSR1, reset: Some(0) },
    ModelledRegister { name: "CSR2", offset: CSR2, reset: Some(PWRRSTF | PINRSTF) },
];

/// The registers of the clock tree on the G0, as [`REGISTERS`] on the C0.
pub const G0_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: CR, reset: Some(G0.cr_reset) },
    ModelledRegister { name: "ICSCR", offset: ICSCR, reset: Some(ICSCR_RESET) },
    ModelledRegister { name: "CFGR", offset: CFGR, reset: Some(0) },
    ModelledRegister { name: "PLLCFGR", offset: PLLCFGR, reset: Some(pll::RESET) },
    ModelledRegister { name: "CIER", offset: CIER, reset: Some(0) },
    ModelledRegister { name: "CIFR", offset: CIFR, reset: Some(0) },
    ModelledRegister { name: "CICR", offset: CICR, reset: Some(0) },
    ModelledRegister { name: "IOPRSTR", offset: IOPRSTR, reset: Some(0) },
    ModelledRegister { name: "AHBRSTR", offset: AHBRSTR, reset: Some(0) },
    ModelledRegister { name: "APBRSTR1", offset: APBRSTR1, reset: Some(0) },
    ModelledRegister { name: "APBRSTR2", offset: APBRSTR2, reset: Some(0) },
    ModelledRegister { name: "CCIPR", offset: CCIPR, reset: Some(0) },
    ModelledRegister { name: "BDCR", offset: CSR1, reset: Some(0) },
    ModelledRegister { name: "CSR", offset: CSR2, reset: Some(PWRRSTF | PINRSTF) },
];

/// Add the C0's RCC.
pub fn c0_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add(&C0, description, chip, cx);
}

/// Add the G0's RCC.
pub fn g0_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add(&G0, description, chip, cx);
}

fn add(
    layout: &'static Layout,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let enables = enables(chip, cx);
    let resets = PeripheralResets::new(chip);
    let mut rcc = Rcc::new(description, layout, (cx.hsi, chip.reset_hz), enables, resets);
    rcc.lsi_hz = cx.shared.lsi.hz();
    rcc.pll_lock = layout.pll.then(|| cx.time("tLOCK"));
    (rcc.outputs, rcc.timer_clocks) = clock_outputs(layout, cx);
    for &selection in layout.kernels {
        let gate = cx.gate(selection.peripheral);
        if gate != Gate::ALWAYS_ON {
            cx.shared.selected.push(gate);
            rcc.kernels.push((gate, selection));
        }
    }
    let net = cx.signal(RTC_DOMAIN_RESET);
    rcc.rtc_reset = Some((cx.sim.driver_add(net, Electrical::PLACEHOLDER), false));
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, rcc);
}

/// The traits of the G071's outputs.
const MEASURED: Traits = Traits { idle: Drive::Low, at_once: true };

/// RCC's wait for the sample that sees LSEON clear. The clock outputs' are 3
/// to 8, and LSCO's 9.
const LSE_RELEASE: u64 = 10;

/// The clock outputs of `layout`, and the nets of
/// [`outputs::TIMER_CLOCKS`], off.
fn clock_outputs(layout: &Layout, cx: &mut Context) -> (Vec<Output>, Vec<Output>) {
    // RCC's other waits are 0 to 2.
    let mut waits = 3..;
    let mut output =
        |&name: &&str, traits| Output::new(name, waits.next().expect("it goes on"), traits, cx);
    let outputs = layout.outputs.iter().map(|name| output(name, layout.output_traits)).collect();
    let timer_clocks = outputs::TIMER_CLOCKS.iter().map(|name| output(name, Traits::UNMEASURED));
    (outputs, timer_clocks.collect())
}

/// The enable registers of `chip`, in their reset state, with the gates
/// from `cx`.
fn enables(chip: &Description, cx: &Context) -> Vec<Enable> {
    let mut enables: Vec<Enable> = vec![];
    for gate in &chip.gates {
        let index = match enables.iter().position(|enable| enable.offset == gate.register) {
            Some(index) => index,
            None => {
                let offset = gate.register;
                enables.push(Enable { offset, value: 0, reset: 0, mask: 0, gates: vec![] });
                enables.len() - 1
            }
        };
        let enable = &mut enables[index];
        enable.mask |= 1 << gate.bit;
        if gate.reset {
            enable.reset |= 1 << gate.bit;
            enable.value = enable.reset;
        }
        enable.gates.push((gate.bit, gate.peripheral.clone(), cx.gate(&gate.peripheral)));
    }
    enables
}

/// The reset flags in RCC_CSR2 that a reset after `cause` sets.
///
/// RM0490 rev 6 section 6.4.23: PWRRSTF is set "when a BOR or POR/PDR
/// occurs", SFTRSTF "when a software reset occurs", IWDGRSTF "when an
/// independent watchdog reset domain occurs", WWDGRSTF "when a window
/// watchdog reset occurs", and PINRSTF "when a system reset from PF2-NRST
/// pin or from any other source occurs". Section 6.1.2 lists the power-on
/// reset among the sources of a system reset. OBLRSTF is set "when a reset from
/// the Option byte loading occurs".
///
/// Leaving Standby is a power reset, but neither a BOR nor a POR nor one of the
/// system resets (sections 6.1.1 and 6.1.2), so it sets none. Leaving Shutdown
/// generates "the brown-out reset" (section 6.1.1), and on the G0 a "power-on
/// reset" (RM0444 rev 6 section 4.3.9).
///
/// As a power reset, leaving Standby clears the C0's flags. The G0's keep
/// theirs: a revision B STM32G071 on a NUCLEO-G071RB has SFTRSTF and PINRSTF
/// after a wake from Standby by the RTC, as before it, and sets none.
// TODO: measure on hardware: the reset flags after Standby on the C0.
fn flags(cause: Reset) -> u32 {
    match cause {
        Reset::PowerOn | Reset::Shutdown => PWRRSTF | PINRSTF,
        Reset::External => PINRSTF,
        Reset::Software => SFTRSTF | PINRSTF,
        Reset::Watchdog => IWDGRSTF | PINRSTF,
        Reset::WindowWatchdog => WWDGRSTF | PINRSTF,
        Reset::OptionBytes => OBLRSTF | PINRSTF,
        // Standby sets none. No peripheral of an STM32 asks for another, and a
        // brown-out is a power-on reset there.
        _ => 0,
    }
}

/// The bits of a register that an access of `size` at byte `offset & 3`
/// covers, and how far its value is shifted.
pub fn lanes(offset: u32, size: Size) -> (u32, u32) {
    let shift = 8 * (offset & 3);
    let mask = match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    };
    (mask << shift, shift)
}

impl Rcc {
    /// RCC as after reset, with the HSI `hsi` and the chip's clock at nominally
    /// `reset_hz`.
    fn new(
        description: &PeripheralDescription,
        layout: &'static Layout,
        (hsi, reset_hz): (Hsi, u64),
        enables: Vec<Enable>,
        resets: PeripheralResets,
    ) -> Self {
        let &[irq] = description.interrupts.as_slice() else { panic!("RCC has one interrupt") };
        let rcc = Rcc {
            base: description.base,
            names: Names::new(description),
            layout,
            hsi,
            cr: layout.cr_reset & !HSIRDY,
            cfgr: 0,
            sysclk_changes: 0,
            // `add` sets the chip's.
            outputs: vec![],
            timer_clocks: vec![],
            lsco: None,
            lsco_to_lsi: None,
            sw: SW_HSISYS,
            sws: SW_HSISYS,
            pllcfgr: pll::RESET,
            pll_since: None,
            pll_ready_until: Time::ZERO,
            // `add` sets the chip's.
            pll_lock: None,
            waker: None,
            hse: None,
            bypass: None,
            hsi_ready_at: Some(Time::ZERO),
            hsi_ready_until: Time::ZERO,
            irq,
            cier: 0,
            cifr: 0,
            enabled_at: [Time::ZERO; 6],
            flagged: [None; 6],
            flag_wait: None,
            ccipr: 0,
            kernels: vec![],
            csr2: flags(Reset::PowerOn),
            csr1: 0,
            lse: None,
            lse_release: None,
            // `add` sets the chip's.
            lsi_hz: 0,
            rtc_reset_at: Time::ZERO,
            rtc_reset: None,
            rtc_enabled_at: Time::ZERO,
            lsi_since: None,
            lsion_since: None,
            lsion_in_standby: false,
            enables,
            resets,
        };
        let hz = rcc.hclk(rcc.cr, rcc.sws, rcc.cfgr);
        assert_eq!(
            hz.map(|rate| rate.nominal_hz),
            Ok(reset_hz),
            "the chip starts at the reset clock"
        );
        rcc
    }

    /// The HSE's frequency, or 0 before HSEON was set.
    fn hse_hz(&self) -> u64 {
        self.hse.as_ref().map_or(0, Oscillator::hz)
    }

    /// The rate of the PLL's input, as `pllcfgr`'s PLLSRC selects it.
    fn pll_input(&self, pllcfgr: u32) -> Rate {
        match pllcfgr & pll::PLLSRC {
            pll::PLLSRC_HSE => self.hse_hz().into(),
            _ => self.hsi.rate,
        }
    }

    /// SYSCLK's rate as a fraction, from `source`, with RCC_CR `cr`.
    fn sysclk(&self, cr: u32, source: u32) -> (Rate, u64) {
        match source {
            SW_HSE => (self.hse_hz().into(), 1),
            SW_LSI => (self.lsi_hz.into(), 1),
            SW_LSE => (LSE_HZ.into(), 1),
            SW_PLLRCLK => {
                let input = self.pll_input(self.pllcfgr);
                let (hz, divider) = pll::r(self.pllcfgr, input.nominal_hz);
                (input.derived(hz), divider)
            }
            _ => (self.hsi.rate, hsidiv(cr)),
        }
    }

    /// HCLK's rate from `source`, with RCC_CR `cr` and RCC_CFGR `cfgr`.
    fn hclk(&self, cr: u32, source: u32, cfgr: u32) -> Result<Rate, PeripheralFault> {
        hclk(self.sysclk(cr, source), cfgr)
    }

    /// When the PLL locks, while PLLON is set and its input runs: tLOCK
    /// after PLLON, or after the HSE is ready if that is later.
    // TODO: measure on hardware how long PLLRDY takes when PLLON is set
    // before HSERDY rises.
    fn pll_ready_at(&self) -> Option<Time> {
        let since = self.pll_since?;
        let input = match self.pllcfgr & pll::PLLSRC {
            pll::PLLSRC_HSE => self.hse.as_ref()?.ready_at()?,
            _ => self.hsi_ready_at?,
        };
        Some(since.max(input) + self.pll_lock?)
    }

    /// When the system clock `source` is ready, while it runs, with the LSI
    /// as in `shared`. HSISYS always is: HSION stays set while it is the
    /// system clock or the PLL's input.
    fn ready_at(&self, source: u32, shared: &Shared) -> Option<Time> {
        match source {
            SW_HSE => self.hse.as_ref()?.ready_at(),
            SW_PLLRCLK => self.pll_ready_at(),
            SW_LSI => shared.lsi.ready_at(),
            SW_LSE => self.lse.as_ref()?.ready_at(),
            _ => self.hsi_ready_at,
        }
    }

    /// Whether the system clock `source` is ready at `now`.
    fn ready(&self, source: u32, now: Time, shared: &Shared) -> bool {
        self.ready_at(source, shared).is_some_and(|at| now >= at)
    }

    /// Ask for the LSI or the LSE to run while it is the system clock
    /// `source`, or no longer ask, at `now`. RM0444 rev 6 section 5.2.7:
    /// "When a clock source is used directly or through the PLL as a system
    /// clock, it is not possible to stop it."
    fn hold(&mut self, source: u32, on: bool, now: Time, shared: &mut Shared) {
        match source {
            SW_LSI => shared.lsi.request(Requester::SysClk, on, now),
            SW_LSE => {
                if let Some(lse) = &mut self.lse {
                    lse.request(Requester::SysClk, on, now);
                    shared.lse.clone_from(&self.lse);
                }
            }
            _ => {}
        }
    }

    /// When the clock of RCC_CIFR's bit `bit` was last ready, while it
    /// runs, with the LSI as in `shared`.
    fn ready_since(&self, bit: usize, shared: &Shared) -> Option<Time> {
        match 1 << bit {
            LSIRDYF => shared.lsi.ready_at(),
            LSERDYF => self.lse.as_ref()?.ready_at(),
            HSIRDYF => self.hsi_ready_at,
            HSERDYF => self.hse.as_ref()?.ready_at(),
            PLLRDYF => self.pll_ready_at(),
            _ => None,
        }
    }

    /// When the clock of `bit` is, or was, ready in a way that sets its flag:
    /// since its enable was last set, and not at a time that set it before.
    fn flag_time(&self, bit: usize, shared: &Shared) -> Option<Time> {
        let at = self.ready_since(bit, shared)?;
        (self.cier >> bit & 1 != 0 && at >= self.enabled_at[bit] && self.flagged[bit] != Some(at))
            .then_some(at)
    }

    /// Set the flags of the clocks that have become ready, and have the chip
    /// poll RCC when the next will.
    ///
    /// RM0444 rev 6 section 5.4.7: each flag is "Set by hardware when" its
    /// clock "becomes stable and" its enable "is set". HSIRDYF is set only
    /// "in a response to setting the HSION", which HSI16's ready time after
    /// reset, before any enable can be set, satisfies.
    fn flags_update(&mut self, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut next: Option<Time> = None;
        for bit in 0..6 {
            match self.flag_time(bit, cx.shared::<Shared>()) {
                Some(at) if at <= now => {
                    self.cifr |= 1 << bit;
                    self.flagged[bit] = Some(at);
                }
                Some(at) => next = Some(next.map_or(at, |next| next.min(at))),
                None => {}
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

    /// Take a new RCC_CIER. RM0444 rev 6 section 5.4.6.
    fn cier_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !self.layout.ready_interrupts != 0 {
            return Err(RESERVED);
        }
        self.flags_update(cx);
        let now = cx.clock.time_of_edge(cx.cycle);
        for bit in 0..6 {
            if (value & !self.cier) >> bit & 1 != 0 {
                self.enabled_at[bit] = now;
            }
        }
        self.cier = value;
        Ok(())
    }

    /// HSIRDY at `now`.
    fn hsi_ready(&self, now: Time) -> bool {
        match self.hsi_ready_at {
            Some(at) => now >= at,
            None => now < self.hsi_ready_until,
        }
    }

    /// HSERDY at `now`.
    fn hse_ready(&self, now: Time) -> bool {
        self.hse.as_ref().is_some_and(|hse| hse.ready(now))
    }

    /// Switch the system clock to the one SW asks for, if it is ready, or
    /// have the chip poll RCC when it will be.
    fn sw_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.sw == self.sws {
            return Ok(());
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if self.ready(self.sw, now, cx.shared::<Shared>()) {
            return self.switch(self.cr, self.sw, self.cfgr, cx);
        }
        let at = self.ready_at(self.sw, cx.shared::<Shared>());
        if let (Some(at), Some(waker)) = (at, &self.waker) {
            let cycle = cx.clock.edge_at_or_after(at);
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
        Ok(())
    }

    /// Go into Stop mode: the HSI, the HSE and the PLL stop, and HSISYS
    /// becomes the system clock.
    fn stop(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.cr & HSIKERON != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with the HSI kept running (RCC_CR HSIKERON)",
            });
        }
        let g0 = matches!(self.layout.series, Series::G0);
        if g0 && self.sws == SW_HSE && self.cr & HSIDIV != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with the HSE as SYSCLK and RCC_CR's HSIDIV not 000, which the \
                       chip fails to enter (ES0418 rev 6 section 2.2.6)",
            });
        }
        if self.outputs_stop() {
            return Err(mco::IN_STOP);
        }
        let gates = &cx.shared::<Shared>().gates;
        if self.on(Kernel::Pllq, self.ccipr, |gate| gates.is_on(gate)) {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with TIM1 or TIM15 clocked on PLLQCLK, which Stop mode stops",
            });
        }
        if self.on(Kernel::Hsi, self.ccipr, |gate| gates.is_on(gate)) {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with a USART or I2C clocked in RCC on the HSI, which it may \
                       request in Stop mode",
            });
        }
        if self.on(Kernel::Lse, self.ccipr, |gate| gates.is_on(gate)) {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with a USART clocked in RCC on the LSE, which runs on in Stop \
                       mode",
            });
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        self.switch((self.cr | HSION) & !(HSEON | PLLON), SW_HSISYS, self.cfgr, cx)?;
        self.sw = SW_HSISYS;
        self.pll_since = None;
        self.range_2_publish(cx);
        if let Some(hse) = &mut self.hse {
            hse.request(Requester::Rcc, false, now);
        }
        self.hse_pins_give(false, cx);
        (self.hsi_ready_at, self.hsi_ready_until) = (None, Time::ZERO);
        if (0..6).any(|bit| self.flag_time(bit, cx.shared::<Shared>()).is_some()) {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode before a clock whose ready interrupt is enabled in RCC_CIER is \
                       ready",
            });
        }
        Ok(())
    }

    /// Wake from Stop mode: the HSI starts.
    ///
    /// RM0490 rev 6 section 6.4.6: HSIRDYF is set only "in response to
    /// setting the HSION", so not here.
    fn wake(&mut self, cx: &BusCx) {
        let ready = Some(cx.clock.time_of_edge(cx.cycle) + self.hsi.start_up);
        self.hsi_ready_at = ready;
        self.flagged[HSIRDYF.trailing_zeros() as usize] = ready;
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        match offset {
            CR => Ok(self.cr),
            ICSCR => Ok(ICSCR_RESET),
            CFGR => Ok(self.cfgr | self.sw | self.sws << 3),
            CIER => Ok(self.cier),
            CIFR => Ok(self.cifr),
            // Write-only.
            CICR => Ok(0),
            PLLCFGR if self.layout.pll => Ok(self.pllcfgr),
            CCIPR => Ok(self.ccipr),
            CSR1 => Ok(self.csr1),
            CSR2 => Ok(self.csr2),
            _ => {
                let enable = self.enables.iter().find(|enable| enable.offset == offset);
                let value = enable.map(|enable| enable.value).or(self.resets.read(offset));
                value.ok_or_else(|| self.names.no_model(offset))
            }
        }
    }

    /// Check a write of `value` to RCC_ICSCR, whose HSICAL is read-only.
    fn icscr_check(value: u32) -> Result<(), PeripheralFault> {
        if value & !(HSITRIM | 0xFF) != 0 {
            return Err(RESERVED);
        }
        if value & HSITRIM != ICSCR_RESET {
            return Err(PeripheralFault::Unmodelled {
                what: "trimming the HSI (RCC_ICSCR HSITRIM)",
            });
        }
        Ok(())
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !self.layout.cr_bits != 0 {
            return Err(RESERVED);
        }
        let value = self.with_hsebyp(value)?;
        if value & CSSON != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the clock security system (RCC_CR CSSON)",
            });
        }
        // HSION is "kept high by hardware as long as the system is clocked
        // with a clock derived from HSI48". RM0444 rev 6 section 5.4.1 has
        // the same of HSI16 used "directly or indirectly as system clock".
        // Otherwise clearing it stops the oscillator.
        let hsi16 = self.pllcfgr & pll::PLLSRC == pll::PLLSRC_HSI16;
        let forced = self.sws == SW_HSISYS || (self.sws == SW_PLLRCLK && hsi16);
        let mut cr = value & (self.layout.cr_kept | PLLON | HSION);
        if forced {
            cr |= HSION;
        }
        if cr & PLLON != 0 && hsi16 && cr & HSION == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the PLL running from HSI16 with HSION clear",
            });
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let gates = &cx.shared::<Shared>().gates;
        let open = |gate| gates.is_on(gate);
        if (cr ^ self.cr) & HSIKERDIV != 0 && self.on(Kernel::Hsi, self.ccipr, open) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of RCC_CR's HSIKERDIV while a USART or I2C on HSIKER is clocked \
                       in RCC",
            });
        }
        self.hsi_check(cr, self.ccipr, open, now)?;
        if cr & !self.cr & HSION != 0 && self.hsi_ready(now) {
            // TODO: measure on hardware: whether the oscillator starts again
            // from the beginning when HSION is set before HSIRDY drops.
            return Err(PeripheralFault::Unmodelled {
                what: "setting RCC_CR's HSION again before HSIRDY drops",
            });
        }
        if cr & !self.cr & HSEON != 0 {
            self.hse_find(cr & HSEBYP != 0, now, cx)?;
        }
        self.hse_check(cr, cx.shared::<Shared>().clocks.range())?;
        let (starts, stops) = (cr & !self.cr & PLLON != 0, self.cr & !cr & PLLON != 0);
        let range = cx.shared::<Shared>().clocks.range();
        if starts {
            if self.pllcfgr & pll::PLLSRC == pll::PLLSRC_HSE && cr & HSEON == 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "starting the PLL from the HSE while HSEON is clear",
                });
            }
            pll::check_start(self.pllcfgr, self.pll_input(self.pllcfgr).nominal_hz, range)?;
        }
        // RM0444 rev 6 section 5.4.1: PLLON "cannot be reset if the PLL
        // clock is used as the system clock".
        if stops && self.sws == SW_PLLRCLK {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing PLLON while the PLL clocks SYSCLK",
            });
        }
        let hse_changes = (cr ^ self.cr) & HSEON != 0;
        let old = self.cr;
        self.switch(cr, self.sws, self.cfgr, cx)?;
        if starts {
            self.pll_since = Some(now);
        } else if stops {
            if self.ready(SW_PLLRCLK, now, cx.shared()) {
                self.pll_ready_until = now + PLL_STOP;
            }
            self.pll_since = None;
        }
        if hse_changes && let Some(hse) = &mut self.hse {
            hse.request(Requester::Rcc, cr & HSEON != 0, now);
            self.hse_pins_give(cr & HSEON != 0, cx);
            self.hse_watch(cx);
        }
        if cr & !old & HSION != 0 {
            self.hsi_ready_at = Some(now + self.hsi.start_up);
        } else if old & !cr & HSION != 0 {
            if self.hsi_ready(now) {
                // "HSIRDY goes low after 6 HSI16 clock cycles."
                self.hsi_ready_until = now + Time::from_ps(6_000_000_000_000 / self.hsi.rate.hz);
            }
            self.hsi_ready_at = None;
        }
        self.range_2_publish(cx);
        self.sw_follow(cx)
    }

    /// `value`, written to RCC_CR, with HSEBYP as the write leaves it.
    ///
    /// RM0490 rev 6 section 6.4.1: "Write access to the bit is only effective
    /// when the HSE oscillator is disabled." RM0444 rev 6 section 5.4.1 has
    /// that it "can be written only if the HSE oscillator is disabled", and not
    /// what becomes of another write.
    fn with_hsebyp(&self, value: u32) -> Result<u32, PeripheralFault> {
        if self.cr & HSEON == 0 || (value ^ self.cr) & HSEBYP == 0 {
            return Ok(value);
        }
        match self.layout.series {
            Series::C0 => Ok(value ^ HSEBYP),
            Series::G0 => Err(PeripheralFault::Unmodelled {
                what: "a change of RCC_CR's HSEBYP while HSEON is set",
            }),
        }
    }

    /// Find the HSE's crystal, or its clock if it is bypassed, for setting
    /// HSEON at `now`.
    fn hse_find(
        &mut self,
        bypassed: bool,
        now: Time,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.hse_ready(now) {
            // TODO: measure on hardware: whether the oscillator starts again
            // from the beginning when HSEON is set before HSERDY drops.
            return Err(PeripheralFault::Unmodelled {
                what: "setting RCC_CR's HSEON again before HSERDY drops",
            });
        }
        let shared = cx.shared::<Shared>();
        if bypassed {
            let pin = shared.hse_input.as_ref();
            let (clock, hse, finding) =
                bypass::find(pin, &shared.inputs, cx.nets, (&BYPASS_HZ, 1), now)?;
            (self.hse, self.bypass) = (Some(hse), Some(clock));
            finding.into_iter().for_each(|finding| cx.report(finding));
            return Ok(());
        }
        let (hse, findings) = crystal::HSE.find(shared.hse_pins.as_ref(), cx.nets, now)?;
        (self.hse, self.bypass) = (Some(hse), None);
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok(())
    }

    /// Give the HSE its pins, or only the one it has while it is bypassed, or
    /// give them back to the ports.
    fn hse_pins_give(&self, to_oscillator: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        match self.bypass {
            Some(_) => shared.hse_input_give(to_oscillator),
            None => shared.hse_pins_give(to_oscillator),
        }
    }

    /// Have the chip poll RCC when the clock of a bypassed HSE changes, while
    /// HSEON is set.
    fn hse_watch(&self, cx: &mut BusCx) {
        if let (true, Some(bypass), Some(waker)) = (self.cr & HSEON != 0, self.bypass, &self.waker)
        {
            bypass.watch(2, waker, cx);
        }
    }

    /// Refuse a change of the clock of a bypassed HSE while HSEON is set.
    fn bypass_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        match self.bypass {
            Some(bypass) if self.cr & HSEON != 0 => bypass.check(cx.nets),
            _ => Ok(()),
        }
    }

    /// Refuse what RCC_CR `cr` asks of the HSE that the model or voltage range
    /// `range` does not allow.
    ///
    /// RM0444 rev 6 section 5.4.1, HSEON: "This bit cannot be reset if the
    /// HSE oscillator is used directly or indirectly as the system clock".
    /// RM0490 rev 6 section 6.4.1 says the same. Table 36 of RM0444 limits
    /// the HSE to 16 MHz in range 2.
    fn hse_check(&self, cr: u32, range: usize) -> Result<(), PeripheralFault> {
        let (starts, stops) = (cr & !self.cr & HSEON != 0, self.cr & !cr & HSEON != 0);
        if starts && range == 2 {
            self.hse_check_in_range_2()?;
        }
        let hse_pll = cr & PLLON != 0 && self.pllcfgr & pll::PLLSRC == pll::PLLSRC_HSE;
        if stops && (self.sws == SW_HSE || hse_pll) {
            // On the G0, the PLL is either the system clock, which HSEON
            // may not stop, or would lose its input.
            return Err(PeripheralFault::Unmodelled {
                what: "clearing HSEON while the HSE clocks SYSCLK or the PLL",
            });
        }
        Ok(())
    }

    /// Refuse an HSE that is too fast for voltage range 2.
    ///
    /// DS12232 rev 5 table 37 allows a clock on OSC_IN of up to 26 MHz there.
    /// RM0444 rev 6 table 36 gives 16 MHz for the HSE, whatever it runs from,
    /// and the model goes by the lower.
    fn hse_check_in_range_2(&self) -> Result<(), PeripheralFault> {
        if self.hse_hz() > 16_000_000 {
            return Err(PeripheralFault::Unmodelled {
                what: "an HSE above 16 MHz in voltage range 2 (RM0444 rev 6 table 36)",
            });
        }
        Ok(())
    }

    /// Tell PWR whether the HSE and the PLL, as they run, allow voltage
    /// range 2, on a chip that has it.
    fn range_2_publish(&self, cx: &mut BusCx) {
        if !self.layout.pll {
            return;
        }
        let check = || {
            if self.cr & HSEON != 0 {
                self.hse_check_in_range_2()?;
            }
            if self.cr & PLLON != 0 {
                pll::check_start(self.pllcfgr, self.pll_input(self.pllcfgr).nominal_hz, 2)?;
            }
            Ok(())
        };
        cx.shared_mut::<Shared>().clocks.ruled_out[1] = check().err();
    }

    /// Take a new RCC_PLLCFGR. RM0444 rev 6 section 5.4.4: the
    /// configuration "can be written only when the PLL is disabled", and
    /// PLLREN "cannot be written when PLLRCLK output of the PLL is selected
    /// for system clock". The other enables may change at any time
    /// (section 5.2.4).
    fn pllcfgr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        pll::check_write(value)?;
        let changed = value ^ self.pllcfgr;
        let now = cx.clock.time_of_edge(cx.cycle);
        if self.cr & PLLON == 0 && now < self.pll_ready_until && changed & !pll::ENABLES != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "changing RCC_PLLCFGR's configuration before PLLRDY is clear, which the \
                       chip ignores",
            });
        }
        if self.cr & PLLON != 0 {
            if changed & !pll::ENABLES != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "changing RCC_PLLCFGR's configuration while PLLON is set",
                });
            }
            let range = cx.shared::<Shared>().clocks.range();
            pll::outputs_check(value, changed & value, self.pll_input(value).nominal_hz, range)?;
        }
        if changed & pll::PLLREN != 0 && self.sws == SW_PLLRCLK {
            return Err(PeripheralFault::Unmodelled {
                what: "writing PLLREN while PLLRCLK is the system clock",
            });
        }
        let gates = &cx.shared::<Shared>().gates;
        self.kernels_check(self.sws, self.cfgr, value, self.ccipr, |gate| gates.is_on(gate))?;
        self.pllcfgr = value;
        self.range_2_publish(cx);
        Ok(())
    }

    fn cfgr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CFGR_BITS | self.layout.mco) != 0 {
            return Err(RESERVED);
        }
        let sw = value & SW;
        if self.layout.pll && sw == SW_PLLRCLK {
            if self.pllcfgr & pll::PLLREN == 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "PLLRCLK as the system clock with PLLREN clear",
                });
            }
        } else if ![SW_HSISYS, SW_HSE, SW_LSI, SW_LSE].contains(&sw) {
            return Err(PeripheralFault::Unmodelled { what: "a reserved SW value in RCC_CFGR" });
        }
        self.outputs_check(value, cx.shared::<Shared>())?;
        let gates = &cx.shared::<Shared>().gates;
        self.kernels_check(sw, value, self.pllcfgr, self.ccipr, |gate| gates.is_on(gate))?;
        let (old_sw, old_cfgr) = (self.sw, self.cfgr);
        self.switch(self.cr, self.sws, value & (HPRE | PPRE | self.layout.mco), cx)?;
        self.sw = sw;
        let result = self.sw_follow(cx);
        if result.is_err() {
            self.sw = old_sw;
            self.switch(self.cr, self.sws, old_cfgr, cx).expect("it was allowed before");
        }
        result
    }

    /// Take a new RCC_CR, system clock and RCC_CFGR, with the clocks they
    /// give, or refuse them and change nothing.
    fn switch(
        &mut self,
        cr: u32,
        source: u32,
        cfgr: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let rate = self.hclk(cr, source, cfgr)?;
        // With the bypassed HSE as SYSCLK, HCLK has its edges.
        let phase = self.hse_edges(source);
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        clocks.ahb_divider_check(hpre(self.cfgr), hpre(cfgr))?;
        let old_divider = clocks.apb_divider();
        clocks.apb_divider_set(ppre(cfgr))?;
        let changed = rate != clocks.rate();
        if changed && let Err(fault) = clocks.hclk_set(rate) {
            clocks.apb_divider_set(old_divider).expect("it was allowed a moment ago");
            return Err(fault);
        }
        if ppre(cfgr) != old_divider {
            cx.shared_mut::<Shared>().gates.pclk_changed();
        }
        match phase {
            Some(phase) if changed || source != self.sws => {
                cx.clock_switch(cx.cycle + 1, rate, phase);
            }
            None if changed => cx.frequency_set(cx.cycle, rate),
            _ => {}
        }
        if changed || source != self.sws || hpre(cfgr) != hpre(self.cfgr) {
            let edge = phase.unwrap_or_else(|| cx.time());
            let sysclk = gate::sysclk(hpre(cfgr), rate.hz, edge);
            cx.shared_mut::<Shared>().hpre = hpre(cfgr);
            gate::sysclk_follow(sysclk, cx);
        }
        if source != self.sws {
            let now = cx.clock.time_of_edge(cx.cycle);
            let shared = cx.shared_mut::<Shared>();
            self.hold(self.sws, false, now, shared);
            self.hold(source, true, now, shared);
        }
        if self.sysclk(cr, source) != self.sysclk(self.cr, self.sws) {
            self.sysclk_changes += 1;
        }
        (self.cr, self.sws, self.cfgr) = (cr, source, cfgr);
        Ok(())
    }

    fn ccipr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !self.layout.ccipr_bits != 0 {
            return Err(RESERVED);
        }
        for selection in self.layout.ccipr {
            let field = (value & selection.field) >> selection.field.trailing_zeros();
            if selection.refused.contains(&field) {
                return Err(PeripheralFault::Unmodelled { what: selection.what });
            }
        }
        let gates = &cx.shared::<Shared>().gates;
        let changed = self
            .kernels
            .iter()
            .filter(|(_, selection)| (value ^ self.ccipr) & selection.field != 0);
        for (gate, selection) in changed.clone() {
            if gates.is_held(*gate) {
                return Err(PeripheralFault::Unmodelled {
                    what: "a change of a kernel clock in RCC_CCIPR while the peripheral runs",
                });
            }
            if !selection.while_clocked && gates.is_on(*gate) {
                return Err(PeripheralFault::Unmodelled {
                    what: "a change of the kernel clock of a USART or I2C in RCC_CCIPR while its \
                           clock is enabled in RCC",
                });
            }
        }
        // A closed gate takes its clock as it opens.
        let changed: Vec<_> = changed.filter(|(gate, _)| gates.is_on(*gate)).copied().collect();
        let open = |gate| gates.is_on(gate);
        self.kernels_check(self.sws, self.cfgr, self.pllcfgr, value, open)?;
        self.hsi_check(self.cr, value, open, cx.clock.time_of_edge(cx.cycle))?;
        self.lse_kernels_check(value, open, cx.clock.time_of_edge(cx.cycle))?;
        for (gate, selection) in changed {
            let kernel = self.kernel(kernel_of(value, &selection), cx);
            gate::select(gate, kernel, cx);
        }
        self.ccipr = value;
        Ok(())
    }

    /// Whether a peripheral that `ccipr` puts on `kernel` has its gate `open`.
    fn on(&self, kernel: Kernel, ccipr: u32, open: impl Fn(Gate) -> bool) -> bool {
        let on = |(gate, selection): &(Gate, KernelSelection)| {
            kernel_of(ccipr, selection) == kernel && open(*gate)
        };
        self.kernels.iter().any(on)
    }

    /// Check that each timer that `ccipr` puts on PLLQCLK, and whose gate is
    /// `open`, may run from it, with SYSCLK `sw`, RCC_CFGR `cfgr` and
    /// RCC_PLLCFGR `pllcfgr`.
    ///
    /// RM0444 rev 6 section 5.2.13: PLLQCLK may be selected "if PCLK is
    /// derived from PLLRCLK, and PLLQCLK frequency is an integer
    /// multiplication by 2 or more of the PCLK frequency, without exceeding
    /// 128 MHz". The PLL's limits keep it below 128 MHz.
    fn kernels_check(
        &self,
        sw: u32,
        cfgr: u32,
        pllcfgr: u32,
        ccipr: u32,
        open: impl Fn(Gate) -> bool,
    ) -> Result<(), PeripheralFault> {
        if !self.on(Kernel::Pllq, ccipr, open) {
            return Ok(());
        }
        let prescaler = hpre(cfgr) * ppre(cfgr);
        let per_pclk = pll::q_per(pllcfgr, prescaler).filter(|&cycles| cycles >= 2);
        if sw == SW_PLLRCLK && pllcfgr & pll::PLLQEN != 0 && per_pclk.is_some() {
            return Ok(());
        }
        Err(PeripheralFault::Unmodelled {
            what: "TIM1 or TIM15 on PLLQCLK without PCLK from PLLRCLK and PLLQCLK a whole \
                   multiple of 2 or more of it (RM0444 rev 6 section 5.2.13)",
        })
    }

    /// The oscillator's clock for a peripheral of [`Layout::kernels`] whose
    /// gate opens with `kernel`, once [`Rcc::kernels_check`] allows it.
    ///
    /// PLLQCLK's edges are taken to fall on HCLK's edge being processed.
    /// Both come from the PLL's VCO, but how their dividers line up is not
    /// known.
    fn kernel(&self, kernel: Kernel, cx: &BusCx) -> gate::Kernel {
        match kernel {
            Kernel::Pclk => gate::Kernel::Pclk,
            Kernel::Sysclk => gate::Kernel::Sysclk,
            Kernel::Pllq => {
                let pclk = ppre(self.cfgr);
                let cycles = pll::q_per(self.pllcfgr, hpre(self.cfgr) * pclk);
                let cycles = cycles.expect("RCC checked that PLLQCLK may clock it");
                let hz = cx.clock.hz() * cycles / pclk;
                gate::Kernel::Own(OscillatorSource::Phased { hz, phase: cx.time(), lead: None })
            }
            Kernel::Hsi => {
                let rate = self.hsi_kernel(self.cr).expect("RCC checked that the HSI may clock it");
                let phase = cx.time();
                gate::Kernel::Own(OscillatorSource::Phased { hz: rate.hz, phase, lead: None })
            }
            Kernel::Lse => {
                let lse = self.lse.as_ref().expect("RCC checked that the LSE runs");
                let phase = lse.ready_at().expect("RCC checked that the LSE runs");
                gate::Kernel::Own(OscillatorSource::Phased { hz: lse.hz(), phase, lead: None })
            }
        }
    }

    /// Check that each USART that `ccipr` puts on the LSE, and whose gate is
    /// `open`, may run from it at `now`: with LSEON set and LSERDY.
    ///
    /// The LSE's edges count from LSERDY's rise, as RCC's other users of it
    /// have them.
    fn lse_kernels_check(
        &self,
        ccipr: u32,
        open: impl Fn(Gate) -> bool,
        now: Time,
    ) -> Result<(), PeripheralFault> {
        let ready = self.lse.as_ref().and_then(Oscillator::ready_at).is_some_and(|at| now >= at);
        if self.on(Kernel::Lse, ccipr, open) && (self.csr1 & LSEON == 0 || !ready) {
            return Err(PeripheralFault::Unmodelled {
                what: "a USART clocked in RCC on the LSE while LSEON is clear or LSERDY is not \
                       yet set",
            });
        }
        Ok(())
    }

    /// The HSI's clock for peripherals, with RCC_CR `cr`: HSI16 on the G0, and
    /// on the C0 HSIKER, HSI48 divided by HSIKERDIV (RM0490 rev 6 section
    /// 6.4.1).
    fn hsi_kernel(&self, cr: u32) -> Result<Rate, PeripheralFault> {
        let divider = match self.layout.series {
            Series::C0 => hsikerdiv(cr),
            Series::G0 => 1,
        };
        if !self.hsi.rate.nominal_hz.is_multiple_of(divider) {
            return Err(PeripheralFault::Unmodelled {
                what: "an HSIKER frequency that is not a whole number of hertz",
            });
        }
        Ok(self.hsi.rate.derived(self.hsi.rate.nominal_hz / divider))
    }

    /// Check that each peripheral that `ccipr` puts on the HSI, and whose gate
    /// is `open`, may run from it, with RCC_CR `cr` at `now`: with HSION set
    /// and HSIRDY.
    ///
    /// The HSI runs for peripherals with HSIKERON set too: RM0490 rev 6
    /// section 6.4.1 has that it "activates the HSI48 oscillator in Run and
    /// Stop modes, regardless of the HSION bit state". The model has neither
    /// when it is ready then nor RM0444's HSIKERON in Run mode, which section
    /// 5.4.1 gives only Stop mode.
    // TODO: measure on hardware: whether a USART on HSI16 runs in Run mode
    // with HSIKERON set and HSION clear, and when.
    fn hsi_check(
        &self,
        cr: u32,
        ccipr: u32,
        open: impl Fn(Gate) -> bool,
        now: Time,
    ) -> Result<(), PeripheralFault> {
        if !self.on(Kernel::Hsi, ccipr, open) {
            return Ok(());
        }
        if cr & HSION == 0 || !self.hsi_ready_at.is_some_and(|at| now >= at) {
            return Err(PeripheralFault::Unmodelled {
                what: "a USART or I2C clocked in RCC on the HSI while HSION is clear or HSIRDY \
                       is not yet set",
            });
        }
        self.hsi_kernel(cr).map(|_| ())
    }

    /// Take a new RCC_CSR1.
    ///
    /// RM0490 rev 6 section 6.4.22: LSERDY and LSECSSD are read-only, and
    /// RTCSEL "cannot be changed anymore unless the RTC domain is reset".
    ///
    /// On the G0, RCC_BDCR ignores writes while DBP is clear (RM0444 rev 6
    /// section 5.4.23).
    fn csr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.layout.dbp && !cx.shared::<Shared>().dbp {
            return Ok(());
        }
        if value & !(CSR1_BITS | self.layout.lsedrv) != 0 {
            return Err(RESERVED);
        }
        let mut value = value & !(LSERDY | LSECSSD);
        let now = cx.clock.time_of_edge(cx.cycle);
        self.lse_check(value, now)?;
        let gates = &cx.shared::<Shared>().gates;
        if self.csr1 & !value & LSEON != 0 && self.on(Kernel::Lse, self.ccipr, |g| gates.is_on(g)) {
            return Err(self.refused(
                "clearing RCC_CSR1's LSEON while a USART on the LSE is clocked in RCC",
                "clearing RCC_BDCR's LSEON while a USART on the LSE is clocked in RCC",
            ));
        }
        if value & LSECSSON != 0 {
            return Err(self.refused(
                "the clock security system on LSE (RCC_CSR1 LSECSSON)",
                "the clock security system on LSE (RCC_BDCR LSECSSON)",
            ));
        }
        if value & RTCRST != 0 {
            if value & (RTCSEL | RTCEN | self.layout.lsedrv | LSEON) != 0 {
                return Err(self.refused(
                    "a write to RCC_CSR1's RTC domain bits while RTCRST holds it in reset",
                    "a write to RCC_BDCR's RTC domain bits while BDRST holds it in reset",
                ));
            }
            if self.csr1 & LSEON != 0 || self.lse_ready(now) {
                return Err(PeripheralFault::Unmodelled {
                    what: "an RTC domain reset while the LSE runs or LSERDY is set",
                });
            }
            if self.csr1 & RTCRST == 0 {
                self.reset_rtc_domain(cx);
            }
        } else {
            value = self.rtcsel_check(value)?;
        }
        // A set of LSEON while LSERDY is still set keeps the crystal.
        let found = match value & !self.csr1 & LSEON {
            0 => None,
            _ if self.lse_release.is_some() || self.lse_ready(now) => None,
            _ => Some(self.lse_find(cx)?),
        };
        if (value ^ self.csr1) & LSCOEN != 0 {
            self.lsco_switch(value & LSCOEN != 0, cx)?;
        }
        let old = self.csr1;
        self.csr1 = value;
        self.lsco_select_note(old, cx.time());
        if let Err(fault) = self.rtcclk_check(old, value, cx.shared::<Shared>()) {
            self.csr1 = old;
            return Err(fault);
        }
        if found.is_some() {
            self.lse = found;
        }
        if (old ^ value) & LSEON != 0 {
            self.lse_request(value & LSEON != 0, cx);
        }
        if value & !old & RTCEN != 0 {
            self.rtc_enabled_at = now;
        }
        if value & RTCRST != 0 {
            // The domain's reset stops the RTC.
            cx.shared_mut::<Shared>().rtc_needs_clock = false;
            cx.shared_mut::<Shared>().tamp_needs_clock = false;
        }
        self.rtc_publish(cx);
        Ok(())
    }

    /// RCC_CSR1 `value` with the RTCSEL that the domain keeps, or a refusal
    /// of an RTCSEL that the domain or the model does not allow.
    ///
    /// Once RTCSEL is set, the C0 refuses a change of it. The G0 keeps it and
    /// takes the rest of the write, as a revision B STM32G071 on a
    /// NUCLEO-G071RB did: 0x8100 written over 0x8200 read back 0x8200.
    fn rtcsel_check(&self, value: u32) -> Result<u32, PeripheralFault> {
        let old = self.csr1 & RTCSEL;
        let value = match self.layout.series {
            Series::G0 if old != 0 => value & !RTCSEL | old,
            _ if old != 0 && value & RTCSEL != old => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a change of RCC_CSR1's RTCSEL once set, which only an RTC domain \
                           reset allows",
                });
            }
            _ => value,
        };
        match value & RTCSEL {
            RTCSEL => Err(self.refused(
                "HSE/32 as the RTC clock (RCC_CSR1 RTCSEL)",
                "HSE/32 as the RTC clock (RCC_BDCR RTCSEL)",
            )),
            _ => Ok(value),
        }
    }

    /// The LSE, off, with its crystal.
    fn lse_find(&self, cx: &mut BusCx) -> Result<Oscillator, PeripheralFault> {
        let accepts = match self.layout.series {
            Series::C0 => crystal::C0_LSE,
            Series::G0 => crystal::LSE,
        };
        let now = cx.clock.time_of_edge(cx.cycle);
        let pins = cx.shared::<Shared>().lse_pins.as_ref();
        let (lse, findings) = accepts.find(pins, cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok(if self.layout.lseon_sampled { lse.with_stop_cycles(4) } else { lse })
    }

    /// Have LSEON ask for the LSE, or no longer ask.
    ///
    /// With [`Layout::lseon_sampled`], a clear of LSEON stops a ready LSE at
    /// the next sample, an even edge counted from LSERDY's rise. A set before
    /// then keeps it running, and one after starts it again as LSERDY drops.
    fn lse_request(&mut self, on: bool, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        let Some(lse) = &mut self.lse else { return };
        let sampled = self.layout.lseon_sampled;
        match on {
            true if self.lse_release.take().is_some() => return,
            true if sampled => lse.request_after_drop(Requester::Rcc, now),
            false if sampled && lse.ready(now) => {
                let k = lse.edge_at_or_after(now).expect("a ready LSE has edges");
                let sample = lse.edge(k + k % 2).expect("a ready LSE has edges");
                self.lse_release = Some(sample);
                self.lse_release_follow(cx);
                return;
            }
            _ => lse.request(Requester::Rcc, on, now),
        }
        let shared = cx.shared_mut::<Shared>();
        shared.lse.clone_from(&self.lse);
        shared.lse_pins_give(on);
    }

    /// Stop the LSE once the sample has come that sees LSEON clear, or have
    /// the chip poll RCC then.
    fn lse_release_follow(&mut self, cx: &mut BusCx) {
        let Some(at) = self.lse_release else { return };
        if cx.clock.time_of_edge(cx.cycle) >= at {
            self.lse_release = None;
            if let Some(lse) = &mut self.lse {
                lse.request(Requester::Rcc, false, at);
            }
            let shared = cx.shared_mut::<Shared>();
            shared.lse.clone_from(&self.lse);
            shared.lse_pins_give(false);
        } else if let Some(waker) = &self.waker {
            // The cycle at that time is another once HCLK changes.
            for wait in [WaitFor::Cycle(cx.clock.edge_at_or_after(at)), WaitFor::Clock] {
                cx.wait(WaitRequest::Cancel(LSE_RELEASE, wait));
                cx.wait(WaitRequest::Wait(LSE_RELEASE, wait, waker.clone()));
            }
        }
    }

    /// Refuse what RCC_CSR1 `value` asks of the LSE that the model does not
    /// allow, at `now`.
    ///
    /// RM0490 rev 6 section 6.2.4: the LSE "drive can be decreased to the
    /// lower drive capability (LSEDRV cleared) when the LSE is ON. However,
    /// once LSEDRV is selected, the drive capability can not be increased if
    /// LSEON is set." RM0444 rev 6 section 5.2.5 says the same of LSEDRV's
    /// two bits.
    fn lse_check(&self, value: u32, now: Time) -> Result<(), PeripheralFault> {
        if value & LSEBYP != 0 {
            return Err(self.refused(
                "the LSE bypass, a clock on OSCX_IN (RCC_CSR1 LSEBYP)",
                "the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)",
            ));
        }
        // RM0444 rev 6 section 5.2.7: the system clock cannot be stopped.
        // The manuals do not say whether LSEON then reads as written.
        if self.csr1 & !value & LSEON != 0 && self.sws == SW_LSE {
            return Err(self.refused(
                "clearing RCC_CSR1's LSEON while the LSE clocks SYSCLK",
                "clearing RCC_BDCR's LSEON while the LSE clocks SYSCLK",
            ));
        }
        let lsedrv = self.layout.lsedrv;
        if self.csr1 & value & LSEON != 0 && value & lsedrv > self.csr1 & lsedrv {
            return Err(self.refused(
                "raising RCC_CSR1's LSEDRV while LSEON is set, which section 6.2.4 rules out",
                "raising RCC_BDCR's LSEDRV while LSEON is set, which section 5.2.5 rules out",
            ));
        }
        if value & LSEON != 0
            && self.csr1 & LSEON == 0
            && self.lse_ready(now)
            && !self.layout.lseon_sampled
        {
            // TODO: measure on hardware: whether the C031 samples LSEON as
            // the G071 does.
            return Err(self.refused(
                "setting RCC_CSR1's LSEON again before LSERDY drops",
                "setting RCC_BDCR's LSEON again before LSERDY drops",
            ));
        }
        Ok(())
    }

    /// The refusal of something the model does not do, as the C0 or the G0
    /// names its register.
    /// Refuse a change of RTCCLK from RCC_CSR1 or RCC_BDCR `old` to `value`
    /// while the RTC or TAMP needs its edges.
    fn rtcclk_check(&self, old: u32, value: u32, shared: &Shared) -> Result<(), PeripheralFault> {
        // RTCCLK, and whether the LSE runs while it is RTCCLK.
        let clock = |domain: RtcDomain, csr1: u32| {
            let lse = domain.source == Some(RtcClock::Lse) && csr1 & LSEON != 0;
            (domain.source, domain.enabled, lse)
        };
        if value & RTCRST != 0 || clock(shared.rtc, old) == clock(self.rtc_domain(), value) {
            return Ok(());
        }
        if shared.rtc_needs_clock {
            return Err(self.refused(
                "a change of RTCCLK in RCC_CSR1 while the RTC needs its edges",
                "a change of RTCCLK in RCC_BDCR while the RTC needs its edges",
            ));
        }
        if shared.tamp_needs_clock {
            return Err(self.refused(
                "a change of RTCCLK in RCC_CSR1 while TAMP samples a tamper input on it",
                "a change of RTCCLK in RCC_BDCR while TAMP samples a tamper input on it",
            ));
        }
        Ok(())
    }

    fn refused(&self, c0: &'static str, g0: &'static str) -> PeripheralFault {
        let what = match self.layout.series {
            Series::C0 => c0,
            Series::G0 => g0,
        };
        PeripheralFault::Unmodelled { what }
    }

    /// LSERDY at `now`.
    fn lse_ready(&self, now: Time) -> bool {
        self.lse.as_ref().is_some_and(|lse| lse.ready(now))
    }

    /// Reset the RTC domain, and wake the peripherals in it to see it.
    fn reset_rtc_domain(&mut self, cx: &mut BusCx) {
        self.rtc_reset_at = cx.clock.time_of_edge(cx.cycle);
        if let Some((driver, high)) = &mut self.rtc_reset {
            *high = !*high;
            cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
        }
    }

    /// The RTC domain as RCC_CSR1 sets it.
    fn rtc_domain(&self) -> RtcDomain {
        let source = match self.csr1 & RTCSEL {
            RTCSEL_LSI => Some(RtcClock::Lsi),
            RTCSEL_LSE => Some(RtcClock::Lse),
            _ => None,
        };
        RtcDomain {
            source,
            enabled: self.csr1 & RTCEN != 0,
            enabled_at: self.rtc_enabled_at,
            held: self.csr1 & RTCRST != 0,
            reset_at: self.rtc_reset_at,
        }
    }

    /// Tell the peripherals the RTC domain, and ask for the LSI while it
    /// clocks the RTC.
    fn rtc_publish(&mut self, cx: &mut BusCx) {
        let domain = self.rtc_domain();
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        let wanted = domain.enabled && domain.source == Some(RtcClock::Lsi);
        shared.lsi.request(Requester::Rtc, wanted, now);
        self.lsi_since = if wanted { shared.lsi.started() } else { None };
        shared.rtc = domain;
    }

    /// Write the bits `mask` covers of RCC_CSR2. RMVF clears the reset flags,
    /// and LSION switches the LSI.
    ///
    /// RM0490 rev 6 section 6.4.23: the reset flags are read-only, RMVF "Set
    /// by software to clear the reset flags", and LSIRDY read-only.
    fn csr2_write(&mut self, mask: u32, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & mask & !CSR2_BITS != 0 {
            return Err(RESERVED);
        }
        if mask & LSION != 0 {
            // RM0444 rev 6 section 5.2.7: the system clock cannot be stopped.
            // The manuals do not say whether LSION then reads as written.
            if self.csr2 & !value & LSION != 0 && self.sws == SW_LSI {
                return Err(PeripheralFault::Unmodelled {
                    what: "clearing LSION while the LSI clocks SYSCLK",
                });
            }
            self.csr2 = self.csr2 & !LSION | value & LSION;
            let now = cx.clock.time_of_edge(cx.cycle);
            let lsi = &mut cx.shared_mut::<Shared>().lsi;
            lsi.request(Requester::Rcc, value & LSION != 0, now);
            self.lsion_since = if value & LSION != 0 { lsi.started() } else { None };
        }
        if mask & RMVF != 0 {
            self.csr2 = self.csr2 & !RMVF | value & RMVF;
            if value & RMVF != 0 {
                self.csr2 &= !RESET_FLAGS;
            }
        }
        Ok(())
    }

    fn write_enable(
        &mut self,
        register: u32,
        mask: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(enable) = self.enables.iter_mut().find(|enable| enable.offset == register) else {
            return Err(self.names.no_model(register));
        };
        let new = (enable.value & !mask) | (value & mask);
        if new & !enable.mask != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "setting a reserved bit in an RCC clock enable register",
            });
        }
        // TODO: check on hardware how many cycles pass before a newly
        // clocked peripheral can be accessed. The model allows it at once.
        for (bit, peripheral, _) in &enable.gates {
            let on = new >> bit & 1 != 0;
            if *peripheral == "FLASH" && !on {
                // RM0490 rev 6 section 6.4.13: FLASHEN "can only be cleared
                // when the flash memory is in power down mode".
                return Err(PeripheralFault::Unmodelled {
                    what: "stopping the flash memory's clock",
                });
            }
        }
        let gates: Vec<_> =
            enable.gates.iter().map(|&(bit, _, gate)| (gate, new >> bit & 1 != 0)).collect();
        let shared = cx.shared::<Shared>();
        let open = |gate| match gates.iter().find(|&&(other, _)| other == gate) {
            Some(&(_, on)) => on,
            None => shared.gates.is_on(gate),
        };
        self.kernels_check(self.sws, self.cfgr, self.pllcfgr, self.ccipr, open)?;
        self.hsi_check(self.cr, self.ccipr, open, cx.clock.time_of_edge(cx.cycle))?;
        self.lse_kernels_check(self.ccipr, open, cx.clock.time_of_edge(cx.cycle))?;
        // A peripheral whose gate opens takes its kernel clock as it does.
        let opens =
            |(gate, _): &&(Gate, KernelSelection)| open(*gate) && !shared.gates.is_on(*gate);
        let kernels: Vec<_> = self.kernels.iter().filter(opens).copied().collect();
        for (gate, selection) in kernels {
            let kernel = self.kernel(kernel_of(self.ccipr, &selection), cx);
            cx.shared_mut::<Shared>().gates.kernel_set(gate, kernel);
        }
        gate::switch(&gates, cx)?;
        let enable = self.enables.iter_mut().find(|enable| enable.offset == register);
        enable.expect("it was found a moment ago").value = new;
        Ok(())
    }
}

impl Rcc {
    fn register_read(&mut self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        if offset & !3 == CR && size == Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte access to RCC_CR, which the bus does not support",
            });
        }
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    fn register_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        let register = offset & !3;
        if register == CR && size == Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte access to RCC_CR, which the bus does not support",
            });
        }
        let (mask, shift) = lanes(offset, size);
        let value = value << shift & mask;
        let lsco = self.lsco_setup(cx.shared());
        let result = match register {
            CIER => {
                let new = (self.cier & !mask) | value;
                self.cier_write(new, cx)
            }
            CICR => {
                if value & !(self.layout.ready_interrupts | CSS_CLEARS) != 0 {
                    return Err(RESERVED);
                }
                self.flags_update(cx);
                self.cifr &= !value;
                Ok(())
            }
            CR | ICSCR | CFGR | CCIPR | CSR1 | PLLCFGR => {
                // A narrow write keeps the other bytes as they read.
                let new = (self.register(register)? & !mask) | value;
                match register {
                    CR => self.cr_write(new, cx),
                    ICSCR => Rcc::icscr_check(new),
                    CFGR => self.cfgr_write(new & !SWS, cx),
                    PLLCFGR => self.pllcfgr_write(new, cx),
                    CSR1 => self.csr1_write(new, cx),
                    _ => self.ccipr_write(new, cx),
                }
            }
            CSR2 => self.csr2_write(mask, value, cx),
            IOPRSTR..=APBRSTR2 => {
                let new = (self.register(register)? & !mask) | value;
                self.resets.write(register, new, cx)
            }
            _ => self.write_enable(register, mask, value, cx),
        };
        result?;
        // The write may have started a clock whose flag RCC waits for, or
        // stopped one that is put out.
        self.flags_update(cx);
        self.lsco_check(lsco, cx.shared())?;
        self.outputs_check(self.cfgr, cx.shared::<Shared>())
    }
}

/// RCC takes byte, halfword and word accesses, except RCC_CR, which takes
/// no byte accesses (RM0490 rev 6 section 6.4).
impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.lse_release_follow(cx);
        let offset = addr - self.base;
        if offset & !3 == CR && size != Size::Byte {
            let now = cx.clock.time_of_edge(cx.cycle);
            let ready = self.ready(SW_PLLRCLK, now, cx.shared()) || now < self.pll_ready_until;
            let pllrdy = if ready { PLLRDY } else { 0 };
            let hserdy = if self.hse_ready(now) { HSERDY } else { 0 };
            let hserdy = hserdy | if self.hsi_ready(now) { HSIRDY } else { 0 };
            let (mask, shift) = lanes(offset, size);
            let cr = self.register(CR)? | pllrdy | hserdy;
            return Ok((cr & mask) >> shift);
        }
        if offset & !3 == CIFR {
            self.flags_update(cx);
        }
        if offset & !3 == CSR1 {
            let ready = self.lse_ready(cx.clock.time_of_edge(cx.cycle));
            let (mask, shift) = lanes(offset, size);
            let csr1 = self.csr1 | if ready { LSERDY } else { 0 };
            return Ok((csr1 & mask) >> shift);
        }
        if offset & !3 == CSR2 {
            // LSIRDY, from the oscillator.
            let ready = cx.shared::<Shared>().lsi.ready(cx.clock.time_of_edge(cx.cycle));
            let (mask, shift) = lanes(offset, size);
            let csr2 = self.csr2 | if ready { LSIRDY } else { 0 };
            return Ok((csr2 & mask) >> shift);
        }
        self.register_read(addr, size)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.lse_release_follow(cx);
        self.register_write(addr, size, value, cx)
    }
}

/// The system clock switches when the clock SW asks for becomes ready.
impl Peripheral for Rcc {
    fn poll(&mut self, cx: &mut BusCx) {
        self.lse_release_follow(cx);
        if self.lsion_in_standby && cx.shared::<Shared>().woken_until.is_some() {
            self.lsion_in_standby = false;
            let now = cx.clock.time_of_edge(cx.cycle);
            cx.shared_mut::<Shared>().lsi.request(Requester::Rcc, false, now);
        }
        let followed = self.bypass_check(cx).and_then(|()| self.sw_follow(cx));
        if let Err(fault) = followed.and_then(|()| self.outputs_follow(cx)) {
            cx.fault(fault);
        }
        self.timer_clocks_follow(cx);
        self.lsco_follow(cx);
        self.hse_watch(cx);
        self.flags_update(cx);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            // The RTC domain of the C0 has no supply then, and that of the G0
            // keeps its own, but the LSI stops (RM0444 rev 6 table 27).
            Some(_)
                if cx.shared::<Shared>().standby == Some(Reset::Shutdown)
                    && self.layout.rtc_in_standby
                    && self.lsi_since.is_some() =>
            {
                return Err(PeripheralFault::Unmodelled {
                    what: "Shutdown mode with the RTC on the LSI, which stops",
                });
            }
            // Standby and Shutdown switch RCC off, and reset it.
            Some(_) => match cx.shared::<Shared>().standby {
                Some(mode) => self.lsco_standby_check(mode)?,
                None => self.stop(cx)?,
            },
            None => self.wake(cx),
        }
        Ok(())
    }

    /// The clock ready interrupt, while a flag is set, its enable cleared
    /// since or not.
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.cifr != 0 { 1 << self.irq } else { 0 }
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// The registers go back to their reset values. The clock tree and the
    /// gates they set are shared, and the chip puts those back itself.
    ///
    /// RM0490 rev 6 section 6.4.1 and RM0444 rev 6 section 5.4.1: a reset other
    /// than power-on keeps RCC_CR's HSEBYP. RM0490 section 6.4.23:
    /// RCC_CSR2 "is reset upon system reset, except for reset flags that are
    /// only reset upon power reset", and the reset sets its own flags.
    /// Section 6.4.22: RCC_CSR1 is reset only with the RTC domain, which a
    /// power-on reset resets (section 6.1.3). Other resets keep it, and the
    /// LSI while the RTC asks for it.
    ///
    /// Standby and Shutdown take the supply from all of it (section 6.1.1), the
    /// C0's RCC_CSR1 and LSE included, which do not run there (table 27). The
    /// G0's RTC domain keeps its own (RM0444 rev 6 section 5.1.1).
    ///
    /// LSION keeps the LSI on in the G0's Standby, which resets it only as the
    /// chip wakes: a revision B STM32G071 on a NUCLEO-G071RB has LSCO go on in
    /// Standby on an LSI that only LSION keeps on.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let kept = self.lsion_since.take().filter(|_| {
            cause == Reset::Standby && self.layout.rtc_in_standby && self.csr2 & LSION != 0
        });
        self.lsion_in_standby = kept.is_some();
        if let Some(started) = kept {
            cx.shared_mut::<Shared>().lsi.resume(Requester::Rcc, started);
        }
        let unpowered = matches!(cause, Reset::PowerOn | Reset::Standby | Reset::Shutdown);
        if unpowered && (cause == Reset::PowerOn || !self.layout.rtc_in_standby) {
            self.csr1 = 0;
            self.rtc_reset_at = cx.clock.time_of_edge(cx.cycle);
            self.lsi_since = None;
            self.lse = None;
            self.lse_release = None;
        } else {
            if let Some(started) = self.lsi_since {
                cx.shared_mut::<Shared>().lsi.resume(Requester::Rtc, started);
            }
            // The reset makes HSISYS the system clock, so the LSE runs on
            // only if LSEON or the RTC asks for it.
            if let Some(lse) = &mut self.lse {
                lse.request(Requester::SysClk, false, cx.clock.time_of_edge(cx.cycle));
            }
            let shared = cx.shared_mut::<Shared>();
            shared.lse.clone_from(&self.lse);
            shared.lse_pins_give(self.csr1 & LSEON != 0 || self.lse_release.is_some());
            lsco_pin_give(self.csr1 & LSCOEN != 0, cx);
        }
        self.lsco.iter_mut().for_each(Output::wait_forget);
        self.lsco_to_lsi = None;
        cx.shared_mut::<Shared>().rtc = self.rtc_domain();
        let outputs = self.outputs.iter_mut().chain(&mut self.timer_clocks);
        outputs.for_each(|output| output.reset(cx));
        (self.hse, self.bypass) = (None, None);
        let hsebyp = if unpowered { 0 } else { self.cr & HSEBYP };
        (self.cr, self.cfgr, self.ccipr) = (self.layout.cr_reset & !HSIRDY | hsebyp, 0, 0);
        (self.sw, self.sws, self.pllcfgr, self.pll_since) =
            (SW_HSISYS, SW_HSISYS, pll::RESET, None);
        self.pll_ready_until = Time::ZERO;
        // The reset waits for HSI, which it switches on.
        (self.hsi_ready_at, self.hsi_ready_until) = (Some(Time::ZERO), Time::ZERO);
        (self.cier, self.cifr, self.flagged) = (0, 0, [None; 6]);
        if let Some(cycle) = self.flag_wait.take() {
            cx.wait(WaitRequest::Cancel(1, WaitFor::Cycle(cycle)));
        }
        let keeps = !unpowered || cause == Reset::Standby && self.layout.flags_in_standby;
        let kept = if keeps { self.csr2 & RESET_FLAGS } else { 0 };
        self.csr2 = kept | flags(cause);
        for enable in &mut self.enables {
            enable.value = enable.reset;
        }
        // The gates close, and the timers in oscillators follow the chip
        // again.
        for (domain, _) in cx.shared::<Shared>().gates.oscillators() {
            cx.oscillator_stop(domain);
        }
        for &(gate, _) in &self.kernels {
            cx.shared_mut::<Shared>().gates.kernel_set(gate, gate::Kernel::Pclk);
        }
        self.resets.reset();
        Ok(())
    }
}

#[cfg(feature = "stm32f3")]
pub mod f3;
#[cfg(feature = "stm32f4")]
pub mod f4;
mod lsco;
#[cfg(feature = "stm32u5")]
pub mod u5;
use lsco::lsco_pin_give;
pub mod outputs;
mod pll;

#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod lsco_tests;

#[cfg(all(test, feature = "stm32c0"))]
mod lse_tests;

#[cfg(all(test, feature = "stm32c0"))]
mod rtc_tests;

#[cfg(all(test, feature = "stm32c0"))]
mod tests {
    use microsim_arm::Config;
    use microsim_arm::mcu::Builder;
    use microsim_core::param::Param;
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::Family;
    use crate::clocks::TOO_FAST;
    use crate::stm32c031::device;
    #[cfg(feature = "stm32g0")]
    use crate::testing::crystal_add;

    #[cfg(feature = "stm32g0")]
    mod g0;
    #[cfg(feature = "stm32g0")]
    mod hse;
    #[cfg(feature = "stm32g0")]
    mod hsi;
    #[cfg(feature = "stm32g0")]
    mod interrupts;
    #[cfg(feature = "stm32g0")]
    mod low_speed;

    /// RCC refusing something it does not model.
    fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what })
    }

    struct Bench {
        sim: Sim,
        rcc: Rcc,
        clock: Clock,
        shared: Shared,
        gates: Vec<(&'static str, Gate)>,
        /// The frequency the last write asked the chip's clock to change to.
        switched: Option<u64>,
        /// The cycle of the accesses.
        cycle: u64,
    }

    /// RCC of the STM32C031.
    fn bench() -> Bench {
        bench_of(device())
    }

    /// RCC of `device`.
    fn bench_of(device: &'static Description) -> Bench {
        let hz = device.reset_hz;
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let mut builder = Builder::new("TEST", Config::cortex_m0plus(), hz);
        let mut chip = sim.component_build("U1", None).on(rails);
        let start_up = device.hsi_start_up.nearest(Param::Typical, 0).unwrap();
        let hsi = Hsi { rate: device.family.hsi.hz.into(), start_up };
        let oscillators = (hsi, crate::lsi::TEST);
        let mut cx =
            Context::new(&mut chip, &mut builder, device.family, &device.gates, oscillators);
        // In place of the ports, which take the pins on a whole chip.
        let pads = device.lse_pins.iter().chain(&device.hse_pins).flatten();
        for pad in pads {
            cx.pin(pad);
        }
        cx.shared.lse_pins = cx.crystal_pins(device, &device.lse_pins, Some(rails.gnd));
        cx.shared.hse_pins = cx.crystal_pins(device, &device.hse_pins, Some(rails.gnd));
        let gates =
            ["GPIOA", "USART1", "USART2", "FLASH"].map(|name| (name, cx.gate(name))).to_vec();
        let description = device.peripheral("RCC").unwrap();
        let layout = if device.family == Family::C0 { &C0 } else { &G0 };
        let resets = PeripheralResets::new(device);
        let mut rcc = Rcc::new(description, layout, (cx.hsi, hz), enables(device, &cx), resets);
        rcc.lsi_hz = cx.shared.lsi.hz();
        let lock = device.parameters.iter().find(|parameter| parameter.symbol == "tLOCK");
        rcc.pll_lock = lock.and_then(|lock| lock.time()?.typical);
        (rcc.outputs, rcc.timer_clocks) = clock_outputs(layout, &mut cx);
        let shared = cx.shared;
        let clock = Clock::new(hz);
        Bench { sim, rcc, clock, shared, gates, switched: None, cycle: 1 }
    }

    impl Bench {
        fn read(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.rcc.read(self.rcc.base + offset, size, &mut cx)
        }

        fn write(&mut self, offset: u32, size: Size, value: u32) -> Result<(), PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            let result = self.rcc.write(self.rcc.base + offset, size, value, &mut cx);
            self.switched = cx.frequency_take().map(|change| change.rate.hz);
            result
        }

        /// Poll RCC, as the chip does when RCC's wait ends.
        fn poll(&mut self) {
            let mut effects = vec![];
            let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.rcc.poll(&mut cx);
            self.switched = cx.frequency_take().map(|change| change.rate.hz);
        }

        fn gate(&self, name: &str) -> bool {
            self.shared.gates.is_on(self.gates.iter().find(|(n, _)| *n == name).unwrap().1)
        }
    }

    /// RM0490 rev 6 section 6.4: reset values of CR, CFGR, CCIPR and the enable
    /// registers. Only FLASHEN is set.
    #[test]
    fn registers_start_with_their_reset_values() {
        let mut b = bench();
        assert_eq!(b.read(CR, Size::Word), Ok(0x0000_1540));
        assert_eq!(b.read(CFGR, Size::Word), Ok(0));
        assert_eq!(b.read(CCIPR, Size::Word), Ok(0));
        assert_eq!(b.read(0x34, Size::Word), Ok(0));
        assert_eq!(b.read(0x38, Size::Word), Ok(0x0000_0100));
        assert_eq!((b.read(0x3C, Size::Word), b.read(0x40, Size::Word)), (Ok(0), Ok(0)));
        assert!(b.gate("FLASH") && !b.gate("USART1") && !b.gate("USART2") && !b.gate("GPIOA"));
    }

    /// RM0490 rev 6 section 6.4: a reset puts CR, CFGR, CCIPR and the enable
    /// registers back to their reset values.
    #[test]
    fn a_reset_puts_the_registers_back() {
        let mut b = bench();
        b.write(CR, Size::Word, 0x0000_0D40).unwrap(); // HSIDIV 2
        b.write(CFGR, Size::Word, 0b1000 << 8).unwrap(); // HPRE 2
        b.write(CCIPR, Size::Word, 0b10 << 12).unwrap(); // I2C1SEL
        b.write(0x40, Size::Word, 1 << 14).unwrap(); // USART1EN
        b.write(0x34, Size::Word, 1).unwrap(); // GPIOAEN
        reset(&mut b, Reset::External);
        assert_eq!(b.read(CR, Size::Word), Ok(0x0000_1540));
        assert_eq!((b.read(CFGR, Size::Word), b.read(CCIPR, Size::Word)), (Ok(0), Ok(0)));
        assert_eq!(b.read(0x38, Size::Word), Ok(0x0000_0100));
        assert_eq!((b.read(0x34, Size::Word), b.read(0x40, Size::Word)), (Ok(0), Ok(0)));
    }

    /// Reset `b`'s RCC after `cause`.
    fn reset(b: &mut Bench, cause: Reset) {
        let mut effects = vec![];
        let mut cx = BusCx::new(1, b.sim.nets(), &b.clock, &mut effects).with_shared(&mut b.shared);
        b.rcc.reset(cause, &mut cx).unwrap();
    }

    /// After power-on, RCC_CSR2's reset flags are PWRRSTF and PINRSTF.
    ///
    /// RM0490 rev 6 section 6.4.23: PWRRSTF, bit 27, is set "when a BOR or
    /// POR/PDR occurs", and PINRSTF, bit 26, "when a system reset from PF2-NRST
    /// pin or from any other source occurs". Section 6.1.2 has the power-on
    /// reset among the sources of a system reset.
    #[test]
    fn after_power_on_the_reset_flags_are_pwrrstf_and_pinrstf() {
        let mut b = bench();
        assert_eq!(b.read(CSR2, Size::Word), Ok(0x0C00_0000));
        reset(&mut b, Reset::PowerOn);
        assert_eq!(b.read(CSR2, Size::Word), Ok(0x0C00_0000));
    }

    /// A reset adds its flags to those of earlier resets, and only a power
    /// reset clears them.
    ///
    /// RM0490 rev 6 section 6.4.23: the register "is reset upon system reset,
    /// except for reset flags that are only reset upon power reset". SFTRSTF,
    /// bit 28, is set "when a software reset occurs", and WWDGRSTF, bit 30,
    /// "when a window watchdog reset occurs". OBLRSTF, bit 25, is set "when a
    /// reset from the Option byte loading occurs".
    #[test]
    fn a_reset_adds_its_flags_until_a_power_reset() {
        let mut b = bench();
        b.write(CSR2, Size::Word, RMVF).unwrap();
        reset(&mut b, Reset::External);
        assert_eq!(b.read(CSR2, Size::Word), Ok(PINRSTF));
        reset(&mut b, Reset::Software);
        assert_eq!(b.read(CSR2, Size::Word), Ok(SFTRSTF | PINRSTF));
        reset(&mut b, Reset::WindowWatchdog);
        assert_eq!(b.read(CSR2, Size::Word), Ok(WWDGRSTF | SFTRSTF | PINRSTF));
        reset(&mut b, Reset::OptionBytes);
        let flags = 1 << 25 | WWDGRSTF | SFTRSTF | PINRSTF;
        assert_eq!(b.read(CSR2, Size::Word), Ok(flags));
        reset(&mut b, Reset::PowerOn);
        assert_eq!(b.read(CSR2, Size::Word), Ok(PWRRSTF | PINRSTF));
    }

    /// Writing RMVF clears the reset flags. RMVF reads back as written until
    /// the next reset.
    ///
    /// RM0490 rev 6 section 6.4.23: RMVF, bit 23, is read-write, "Set by
    /// software to clear the reset flags", and the register is reset upon
    /// system reset. Not settled: what RMVF reads after it is written.
    #[test]
    fn rmvf_clears_the_reset_flags() {
        let mut b = bench();
        b.write(CSR2, Size::Word, RMVF).unwrap();
        assert_eq!(b.read(CSR2, Size::Word), Ok(RMVF));
        reset(&mut b, Reset::Software);
        assert_eq!(b.read(CSR2, Size::Word), Ok(SFTRSTF | PINRSTF));
    }

    /// The reset flags are read-only, and a byte write that leaves out RMVF
    /// clears nothing.
    ///
    /// RM0490 rev 6 section 6.4.23: the reset flags are "r", and the RCC
    /// registers take byte accesses (section 6.4).
    #[test]
    fn writes_leave_the_reset_flags_alone_without_rmvf() {
        let mut b = bench();
        b.write(CSR2, Size::Word, 0).unwrap();
        b.write(CSR2 + 3, Size::Byte, 0xFE).unwrap();
        b.write(CSR2, Size::Byte, 0).unwrap();
        assert_eq!(b.read(CSR2, Size::Word), Ok(PWRRSTF | PINRSTF));
        assert_eq!(b.read(CSR2 + 3, Size::Byte), Ok(0x0C));
        b.write(CSR2 + 2, Size::Byte, 0x80).unwrap();
        assert_eq!(b.read(CSR2, Size::Word), Ok(RMVF));
    }

    /// Setting a reserved bit of RCC_CSR2 is a fault.
    ///
    /// RM0490 rev 6 section 6.4.23: bits 22:2 are reserved.
    #[test]
    fn reserved_bits_in_csr2_are_refused() {
        let mut b = bench();
        let what = "setting a reserved bit in an RCC register";
        assert_eq!(b.write(CSR2, Size::Word, 1 << 2), refused(what));
        assert_eq!(b.read(CSR2, Size::Word), Ok(PWRRSTF | PINRSTF));
    }

    /// LSION starts the LSI, and LSIRDY is set once it has started: 80 µs
    /// later with a typical LSI (DS13867 rev 4 table 42). Clearing LSION stops
    /// it, and LSIRDY "goes low after 3 LSI oscillator clock cycles".
    ///
    /// RM0490 rev 6 section 6.4.23: LSION is bit 0 and LSIRDY bit 1.
    #[test]
    fn lsion_starts_the_lsi_and_lsirdy_follows_it() {
        let mut b = bench();
        let flags = PWRRSTF | PINRSTF;
        b.write(CSR2, Size::Byte, LSION).unwrap();
        assert_eq!(b.read(CSR2, Size::Word), Ok(flags | LSION));
        // 80 µs at 12 MHz.
        b.cycle = 1 + 960 - 1;
        assert_eq!(b.read(CSR2, Size::Word), Ok(flags | LSION));
        b.cycle = 1 + 960;
        assert_eq!(b.read(CSR2, Size::Word), Ok(flags | LSION | LSIRDY));
        b.write(CSR2, Size::Byte, 0).unwrap();
        assert_eq!(b.read(CSR2, Size::Word), Ok(flags | LSIRDY));
        // Three periods of 32 kHz: 1125 cycles.
        b.cycle += 1124;
        assert_eq!(b.read(CSR2, Size::Word), Ok(flags | LSIRDY));
        b.cycle += 1;
        assert_eq!(b.read(CSR2, Size::Word), Ok(flags));
        assert_eq!(b.write(CSR2, Size::Word, LSIRDY), Ok(()), "LSIRDY is read-only");
        assert_eq!(b.read(CSR2, Size::Word), Ok(flags));
    }

    /// Each enable bit switches its own peripheral's clock gate.
    ///
    /// RM0490 rev 6 sections 6.4.14 and 6.4.15: USART2EN is bit 17 of APBENR1
    /// and USART1EN bit 14 of APBENR2.
    #[test]
    fn enable_bits_switch_their_gates_and_nothing_else() {
        let mut b = bench();
        b.write(0x3C, Size::Word, 1 << 17).unwrap();
        assert!(b.gate("USART2") && !b.gate("USART1"));
        b.write(0x40, Size::Word, 1 << 14).unwrap();
        assert!(b.gate("USART1"));
        b.write(0x3C, Size::Word, 0).unwrap();
        assert!(!b.gate("USART2") && b.gate("USART1"));
    }

    /// Byte and halfword accesses read and write only their own bytes.
    ///
    /// RM0490 rev 6 section 6.4: the RCC registers "support word, half-word,
    /// and byte access" unless a register says otherwise. RCC_CR takes word and
    /// half-word accesses only (section 6.4.1).
    #[test]
    fn narrow_accesses_touch_only_their_bytes() {
        let mut b = bench();
        b.write(0x40, Size::Word, 1 << 0).unwrap(); // SYSCFGEN
        b.write(0x41, Size::Byte, 1 << 6).unwrap(); // USART1EN, bit 14
        assert_eq!(b.read(0x40, Size::Word), Ok(1 << 14 | 1));
        assert_eq!(b.read(0x41, Size::Byte), Ok(1 << 6));
        assert!(b.gate("USART1"));
        assert_eq!(b.read(CR + 2, Size::Half), Ok(0));
        assert_eq!(b.read(CR, Size::Half), Ok(0x1540));
        // AHB prescaler 2 in the second byte of CFGR.
        b.write(CFGR + 1, Size::Byte, 0b1000).unwrap();
        assert_eq!(b.read(CFGR, Size::Word), Ok(0b1000 << 8));
        // The top half of CR leaves HSIDIV alone.
        b.write(CR, Size::Word, 0x0000_0940).unwrap();
        b.write(CR + 2, Size::Half, 0).unwrap();
        assert_eq!(b.read(CR, Size::Word), Ok(0x0000_0D40));
        // ADCSEL in the top byte of CCIPR leaves I2C1SEL alone.
        b.write(CCIPR, Size::Word, 0b10 << 12).unwrap();
        b.write(CCIPR + 3, Size::Byte, 0b10 << 6).unwrap();
        assert_eq!(b.read(CCIPR, Size::Word), Ok(0b10 << 30 | 0b10 << 12));
    }

    /// A write to an enable register that is refused switches no gate.
    #[test]
    fn a_refused_enable_write_changes_no_gate() {
        let mut b = bench();
        // DMA1EN, but FLASHEN cleared.
        let refusal = refused("stopping the flash memory's clock");
        assert_eq!(b.write(0x38, Size::Word, 1 << 0), refusal);
        let ahbenr = b.rcc.enables.iter().find(|enable| enable.offset == 0x38).unwrap();
        let on = |gate| b.shared.gates.is_on(gate);
        assert!(ahbenr.gates.iter().all(|(_, name, gate)| on(*gate) == (name == "FLASH")));
        assert_eq!(b.read(0x38, Size::Word), Ok(0x0000_0100));
    }

    /// RM0490 rev 6 section 6.4.1: HSISYS is HSI48 divided by HSIDIV. HCLK, the
    /// chip's clock, follows.
    #[test]
    fn hsidiv_sets_the_chip_clock() {
        let mut b = bench();
        b.write(CR, Size::Word, 0x0000_0940).unwrap(); // HSIDIV = 2
        assert_eq!((b.switched, b.shared.clocks.hclk()), (Some(24_000_000), 24_000_000));
        assert_eq!(b.read(CR, Size::Word), Ok(0x0000_0D40), "HSION and HSIRDY stay set");
        b.write(CR, Size::Word, 0x0000_3940).unwrap(); // HSIDIV = 128
        assert_eq!(b.switched, Some(375_000));
        b.write(CR, Size::Word, 0x0000_3940).unwrap();
        assert_eq!(b.switched, None, "no change, no switch");
    }

    /// RM0490 rev 6 section 6.4.3: HCLK is SYSCLK divided by the AHB prescaler,
    /// PCLK is HCLK divided by the APB prescaler.
    #[test]
    fn the_prescalers_divide_hclk_and_pclk() {
        let mut b = bench();
        b.shared.clocks.flash_latency_set(1).unwrap();
        b.write(CR, Size::Word, 0x0000_0140).unwrap(); // HSIDIV = 1: 48 MHz
        for (hpre, divider) in
            [(0b0111, 1), (0b1000, 2), (0b1001, 4), (0b1011, 16), (0b1100, 64), (0b1111, 512)]
        {
            b.write(CFGR, Size::Word, hpre << 8).unwrap();
            assert_eq!(b.shared.clocks.hclk(), 48_000_000 / divider, "HPRE {hpre:#06b}");
        }
        b.write(CFGR, Size::Word, 0).unwrap();
        for (ppre, divider) in [(0b011, 1), (0b100, 2), (0b101, 4), (0b110, 8), (0b111, 16)] {
            b.write(CFGR, Size::Word, ppre << 12).unwrap();
            assert_eq!(b.shared.clocks.apb_divider(), divider, "PPRE {ppre:#05b}");
            assert_eq!(b.switched, None, "PCLK is not the chip's clock");
        }
        assert_eq!(b.read(CFGR, Size::Word), Ok(0b111 << 12));
    }

    /// RM0490 rev 6 table 14: above 24 MHz, flash needs a wait state.
    #[test]
    fn hclk_stays_within_what_the_flash_allows() {
        let mut b = bench();
        // 48 MHz with no wait state.
        assert_eq!(b.write(CR, Size::Word, 0x0000_0140), refused(TOO_FAST));
        assert_eq!(
            (b.switched, b.read(CR, Size::Word)),
            (None, Ok(0x0000_1540)),
            "nothing changed"
        );
        b.shared.clocks.flash_latency_set(1).unwrap();
        b.write(CR, Size::Word, 0x0000_0140).unwrap();
        assert_eq!(b.switched, Some(48_000_000));
    }

    /// A write that the APB side refuses changes HCLK neither, and one that
    /// the flash refuses keeps the APB prescaler.
    #[test]
    fn a_refused_switch_changes_nothing() {
        let mut b = bench();
        b.shared.clocks.pclk_hold(true);
        let refusal = refused("changing the APB prescaler while a peripheral counts PCLK cycles");
        assert_eq!(b.write(CFGR, Size::Word, 0b100 << 12 | 0b1000 << 8), refusal);
        assert_eq!(
            (b.shared.clocks.hclk(), b.shared.clocks.apb_divider(), b.switched),
            (12_000_000, 1, None)
        );
        b.shared.clocks.pclk_hold(false);
        // HSI48 / 1 / 2: 24 MHz, which needs no wait state.
        b.shared.clocks.flash_latency_set(1).unwrap();
        b.write(CR, Size::Word, 0x0000_0140).unwrap();
        b.write(CFGR, Size::Word, 0b1000 << 8).unwrap();
        b.shared.clocks.flash_latency_set(0).unwrap();
        // 48 MHz with no wait state.
        assert_eq!(b.write(CFGR, Size::Word, 0b100 << 12), refused(TOO_FAST));
        assert_eq!(
            (b.shared.clocks.hclk(), b.shared.clocks.apb_divider(), b.switched),
            (24_000_000, 1, None)
        );
        assert_eq!(b.read(CFGR, Size::Word), Ok(0b1000 << 8));
    }

    /// HSION stays set while HSI48 clocks the system.
    ///
    /// RM0490 rev 6 section 6.4.1: HSION is "Kept high by hardware as long as
    /// the system is clocked with a clock derived from HSI48".
    #[test]
    fn hsion_cannot_be_cleared_while_it_clocks_the_system() {
        let mut b = bench();
        b.write(CR, Size::Word, 0x0000_1040).unwrap();
        assert_eq!(b.read(CR, Size::Word), Ok(0x0000_1540));
    }

    /// The kernel clock selections of peripherals without a model read back as
    /// written.
    ///
    /// RM0490 rev 6 section 6.4.20: ADCSEL and I2S1SEL are read/write.
    #[test]
    fn kernel_clock_selections_for_unmodelled_peripherals_are_kept() {
        let mut b = bench();
        b.write(CCIPR, Size::Word, 0b10 << 30).unwrap();
        assert_eq!(b.read(CCIPR, Size::Word), Ok(0b10 << 30));
    }

    /// I2S1 runs on SYSCLK only, as the SPI counts its cycles, and 01 is
    /// reserved.
    ///
    /// RM0490 rev 6 section 6.4.20: I2S1SEL "00: SYSCLK", "01: Reserved", "10:
    /// HSIKER", "11: I2S_CKIN".
    #[test]
    fn i2s1_runs_on_sysclk_only() {
        let mut b = bench();
        let refusal = refused("an I2S1 kernel clock other than SYSCLK (RCC_CCIPR I2S1SEL)");
        assert_eq!(b.write(CCIPR, Size::Word, 0b10 << 14), refusal);
        assert_eq!(b.write(CCIPR, Size::Word, 0b11 << 14), refusal);
        let reserved = refused("a reserved kernel clock selection in RCC_CCIPR");
        assert_eq!(b.write(CCIPR, Size::Word, 0b01 << 14), reserved);
        assert_eq!(b.write(CCIPR, Size::Word, 0), Ok(()));
    }

    /// I2C1 runs from PCLK, SYSCLK or HSIKER, and 11 is reserved.
    ///
    /// RM0490 rev 6 section 6.4.20: I2C1SEL 01 selects SYSCLK, 10 HSIKER and
    /// 11 is "Reserved".
    #[test]
    fn i2c1sel_11_is_reserved() {
        let mut b = bench();
        let refusal = refused("a reserved kernel clock selection in RCC_CCIPR");
        assert_eq!(b.write(CCIPR, Size::Word, 0b11 << 12), refusal);
        assert_eq!(b.write(CCIPR, Size::Word, 0b01 << 12), Ok(()));
        assert_eq!(b.write(CCIPR, Size::Word, 0b10 << 12), Ok(()));
    }

    /// Reserved bits, stopping the flash memory's clock, byte accesses to
    /// RCC_CR and the clock sources without a model are refused.
    ///
    /// RM0490 rev 6 section 6.4.1: RCC_CR "only supports word and half-word
    /// access". Section 6.4.13: FLASHEN "can only be cleared when the flash
    /// memory is in power down mode", which the model does not have.
    #[test]
    fn unmodelled_writes_are_refused() {
        let mut b = bench();
        let reserved = refused("setting a reserved bit in an RCC register");
        // USART3EN does not exist on the C031.
        let refusal = refused("setting a reserved bit in an RCC clock enable register");
        assert_eq!(b.write(0x3C, Size::Word, 1 << 18), refusal);
        let refusal = refused("stopping the flash memory's clock");
        assert_eq!(b.write(0x38, Size::Word, 0), refusal);
        let refusal = refused("a byte access to RCC_CR, which the bus does not support");
        assert_eq!(b.write(CR, Size::Byte, 0x40), refusal);
        let refusal = refused("the HSE on a board without an HSE crystal (RCC_CR HSEON)");
        assert_eq!(b.write(CR, Size::Word, 0x0001_1540), refusal);
        let refusal = refused("the clock security system (RCC_CR CSSON)");
        assert_eq!(b.write(CR, Size::Word, 0x0008_1540), refusal);
        // SYSDIV is reserved on the C031.
        assert_eq!(b.write(CR, Size::Word, 0x0000_1544), reserved);
        // SW 010, HSIUSB48, is reserved on the C031, and 101 on every C0.
        let refusal = refused("a reserved SW value in RCC_CFGR");
        assert_eq!(b.write(CFGR, Size::Word, 0b010), refusal);
        assert_eq!(b.write(CFGR, Size::Word, 0b101), refusal);
        assert_eq!(b.write(CFGR, Size::Word, 1 << 15), reserved);
        assert!(b.write(CR, Size::Word, 0x0000_3940).is_ok());
        // 48 MHz / 128 / 512 is not whole hertz.
        let refusal = refused("an HCLK frequency that is not a whole number of hertz");
        assert_eq!(b.write(CFGR, Size::Word, 0b1111 << 8), refusal);
        let refusal = refused("a reserved kernel clock selection in RCC_CCIPR");
        assert_eq!(b.write(CCIPR, Size::Word, 0b01 << 30), refusal, "ADCSEL 01");
        // FDCAN1SEL is reserved on the C031.
        assert_eq!(b.write(CCIPR, Size::Word, 0b01 << 8), reserved);
        // HSITRIM at 65, and a reserved bit.
        let refusal = refused("trimming the HSI (RCC_ICSCR HSITRIM)");
        assert_eq!(b.write(ICSCR, Size::Word, 0x4100), refusal);
        assert_eq!(b.write(ICSCR, Size::Word, 0xC000), reserved);
        assert_eq!(b.read(CFGR, Size::Word), Ok(0));
        assert_eq!(b.read(CCIPR, Size::Word), Ok(0));
    }

    // RM0490 rev 6 section 6.4.2 and RM0444 rev 6 section 5.4.2: "Reset value:
    // 0x0000 40XX", with HSITRIM at 64. The HAL writes it back.
    #[test]
    fn icscr_resets_to_the_middle_trim_and_takes_it_again() {
        let mut b = bench();
        assert_eq!(b.read(ICSCR, Size::Word), Ok(0x4000));
        assert_eq!(b.write(ICSCR, Size::Word, 0x4000), Ok(()));
        assert_eq!(b.read(ICSCR, Size::Word), Ok(0x4000));
    }
}
