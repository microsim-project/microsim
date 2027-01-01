//! Reset and clock control: PY32F030 Reference Manual V1.6 chapter 8.
//!
//! The PY32F003's lacks the PLL, the LSE and HSIDIV (PY32F003 Reference Manual
//! V1.5 chapter 8), and using them is a fault there. The PY32F002A's also lacks
//! the RTC's clock, the voltage detector's, and the HSI's frequencies but 8 and
//! 24 MHz (PY32F002A Reference Manual V1.4 chapter 8).
//!
//! The PY32F002B's (PY32F002B Reference Manual V1.0 chapter 8) has HSIDIV and
//! the LSE, but no PLL and no RTC, and its HSI runs at 24 MHz alone, from
//! reset. Its HSE is only ever a clock on PA6, which RCC_CR's HSEEN switches
//! on. For the model that is the bypass, and HSEEN is HSEBYP and HSEON in one.
//! There is no HSERDY, and the pin takes the clock in any mode of its port
//! (section 8.1.1). RCC_BDCR takes writes at any time: section 8.6.17 asks for
//! PWR_CR1's DBP, which that chip does not have (section 6.6.1).
// TODO: check that on hardware.
//!
//! The PY32F002B-C's (PY32F002B-C Reference Manual V1.0 chapter 8) differs from
//! that in its HSI, which also runs at 4, 8 and 48 MHz. The PY32L020's
//! (PY32L020 Reference Manual V1.3 chapter 8) is the same with an HSI of 24 and
//! 48 MHz.
//!
//! The PY32F040's (PY32F040 Reference Manual V0.2 chapter 8) has a PLL that
//! also triples its input, start-up counts for the HSE and the drive of its
//! crystal in place of the range, and HCLK and PCLK on MCO.
//!
//! The system clock after reset is HSISYS, the HSI divided by HSIDIV
//! (RCC_CR). RCC_ICSCR's HSI_FS selects the HSI's frequency and HSI_TRIM trims
//! it. The trim that gives a frequency differs from chip to chip, so
//! production programs one for each into the factory configuration, from
//! which firmware copies it: see [`FACTORY`]. At the factory's
//! trim the HSI is off by as much as the chip's parameter fHSI, and it is 0.1 %
//! faster for each step above it (section 8.6.2), or 0.2 % on the PY32F040. Far
//! from the factory's trim that is not known to hold, so more than 4 % away is
//! a fault.
//!
//! The PLL doubles the HSI or the HSE (section 8.6.4). RCC_CFGR's SW asks for
//! a system clock, and SWS shows the one in use, which follows SW once the
//! clock asked for is ready. HCLK is SYSCLK divided by the AHB prescaler, and
//! PCLK is HCLK divided by the APB prescaler. The flash wait states limit HCLK:
//! see [`crate::flash`].
//!
//! The enable registers switch the clock gates of the peripherals, and the
//! reset registers hold peripherals in reset (sections 8.6.9 to 8.6.12, see
//! [`microsim_stm32::peripheral_reset`]). RCC_CSR has the reset flags, and
//! switches the LSI. RCC_BDCR switches the LSE, while PWR_CR1's DBP lets it
//! (section 8.6.18), and is kept through all but a power reset. So is RCC_ICSCR
//! (section 8.6.2), so that the HSI keeps its frequency through a system reset.
//!
//! RCC_BDCR also selects the RTC's clock, the LSI, the LSE or HSE / 128, and
//! enables it, which starts the RTC (see [`crate::rtc`]). It keeps running
//! through a system reset, and so does the LSI under it (section 24.3.2). BDRST
//! holds the RTC in reset and clears RTCSEL and RTCEN. A system reset and Stop
//! mode stop the HSE, and are refused while it clocks the RTC.
// TODO: measure on hardware: what RCC_ICSCR reads after power-on. Section
// 8.6.2 gives 0x00FF_10FF, but also has the hardware write the factory's trim
// and switch to 8 MHz, which the model does. Puya's SVD gives 0x1000_0000.
// TODO: measure on hardware: whether a system reset keeps HSI_FS. The model
// does, as the register is "reset by POR/BOR".
// TODO: measure on hardware: how long the HSI takes to settle after RCC_ICSCR
// changes. The model changes it at once.
//!
//! Stop mode turns off the PLL, the HSI and the HSE, and clears PLLON and HSEON
//! (section 8.6.1). The chip wakes from it on HSISYS, with SW at 0 and the HSI
//! at the frequency it had, not divided (table 6-1): HSIDIV goes back to 0
//! (Puya's application note AN1065 V1.6). The prescalers stay. The model
//! switches as the chip goes into Stop mode, where HCLK is stopped anyway. The
//! LSI and the LSE run on. RCC refuses Stop mode on either as the system clock,
//! which table 6-1 rules out, and before one is ready whose ready interrupt is
//! enabled.
// TODO: measure on hardware: whether waking sets HSIRDYF (the model: no).
//!
//! What Puya's application note AN1065 V1.6 section 7 warns of is a finding, an
//! [`Erratum`](microsim_core::FindingKind::Erratum), as it does not say what
//! goes wrong:
//!
//! - a PLL input other than 24 MHz, though Datasheet V1.8 table 5-17 has the
//!   PLL of most parts take 16 to 24 MHz
//! - Stop mode with PLLON set, though section 8.6.1 has the hardware clear it
//! - with an APB prescaler of n above 1, an access to a peripheral's registers
//!   less than n + 2 cycles after its reset
//! - on the parts marked "-E", a division of the HSI by HSIDIV
//!
//! The note is not about the PY32F002B and the PY32F002B-C, which have none of
//! these. AN1034E V1.7 section 11 warns of the last on the PY32F040, and does
//! not support a division by HSIDIV there, which is a finding too. An HPRE that
//! goes from 8 to 1 to 7 hangs that chip's clock, which is a fault.
//!
//! The note's section 16 also has the HSE switched on before the LSE if that is
//! to clock the LPTIM, but for the parts marked "-E": see [`crate::lptim`].
// TODO: AN1065 section 7 also asks for a flash latency of 1 whenever the PLL is
// on. The model asks for it when HCLK is above 24 MHz, as section 4.8.1 does.
// Check on hardware whether it matters with the PLL divided to 24 MHz.
//!
//! With RCC_CR's HSEBYP the HSE runs from a clock on OSC_IN in place of a
//! crystal, and with RCC_BDCR's LSEBYP the LSE from one on OSC32_IN: see
//! [`microsim_stm32::bypass`]. CSSON and LSECSSON have the clock security
//! systems watch them: see [`css`].
//!
//! LSECSSON switches the LSI on, and so does a hardware watchdog. RCC_CSR's
//! LSION is then set, and firmware can clear it (section 8.6.19), which leaves
//! the watchdog its LSI. A reset leaves LSECSSON, and so sets LSION again. The
//! manuals of the PY32F040 and the PY32F07x only have the hardware "enable" the
//! LSI (PY32F040 Reference Manual V0.2 section 8.5.19), so LSION stays as it
//! is there, and the LSI runs for as long as LSECSSON is set.
// TODO: measure on hardware what LSION reads then on the PY32F040, and on the
// PY32F031, whose manual says nothing of the bit (the model: 1).
//!
//! RCC_CFGR puts a clock out on the pin MCO: see [`outputs`].
//!
//! Not modelled, and a fault: the clock output LSCO of the chips before the
//! PY32F040, MCO of the HSI_10M, HSE/128 for the RTC, the LSI's trim and the
//! start-up times of the LSI and the PY32F002B's LSE (RCC_ICSCR and RCC_ECSCR),
//! the NRST filter's switch, the clock of the flash and the SRAM in sleep mode,
//! an oscillator that the board or RCC_ECSCR does not provide for, reserved
//! values, and an HCLK that is not a whole number of hertz.
//!
//! RCC_CCIPR selects the clocks of the LPTIM, the comparators and the filter of
//! the voltage detector: see [`crate::lptim`], [`crate::comp`] and
//! [`crate::pwr`]. For the last two it is PCLK or the low-speed clock LSC,
//! which RCC_BDCR's LSCOSEL makes the LSI or the LSE. The PY32F002B has
//! COMP1SEL and COMP2SEL at bits 10 and 11, not 8 and 9. Puya's HAL writes them
//! at both places at once there, which the model takes if both agree. RCC
//! refuses to change a clock or to stop it while its peripheral is enabled. It
//! refuses to stop the RTC's clock too, but by BDRST. On the PY32F072, CANSEL
//! selects the clock of the CAN controller.
//!
//! The PY32F040 has no pin LSCO. There RCC_BDCR's LSCOEN gives the LSC to the
//! LCD controller (PY32F040 Reference Manual V0.2 section 15.4).
//!
//! The PY32F040-E's (PY32F040-E Reference Manual V0.2 chapter 8) is the
//! PY32F040's but for this:
//!
//! - TIMDIV_EN in RCC_APBENR1 has the timers run on PCLK where they run on
//!   twice PCLK without it. It is where the PY32F040 has RTCAPBEN, and the
//!   RTC's registers always have their clock.
//! - HSIDIV and the clock security systems are in the manual, but not in Puya's
//!   header for the chip, nor in its HAL, so using them is a fault.
//! - The filter of NRST is 40 µs wide.
//! - Before Stop mode, firmware has to switch the system clock from the PLL or
//!   the HSE to the HSI, "to ensure successful system clock switching" (section
//!   6.3.1). Not to is a finding, as the manual does not say what goes wrong.
//!
//! Section 8.5.16 has SYSCFGEN set after reset, and Puya's SVD not. The model
//! goes by the latter, with which firmware that does not set it faults.
//!
//! The PY32F031's (PY32F031 Reference Manual V0.6 chapter 8) is the PY32F040's
//! but for this:
//!
//! - RCC_PLLCFGR's PLLSRC has one bit, as the PY32F030's, and RCC_CR no divider
//!   for the ADC.
//! - TIMCLKCTRL in RCC_CCIPR has the timers run on PCLK where they run on twice
//!   PCLK without it.
//! - LSCOEN is in the drawing of RCC_BDCR alone, not in its table or in Puya's
//!   header, so setting it is a fault. The LSC reaches the LCD controller
//!   without it.
//! - Before Stop mode, firmware has to switch to the HSI and switch the PLL off
//!   (section 6.3.2, and AN1038 V1.6). Not to is a finding.
//! - SYSCFGEN is as on the PY32F040-E (section 8.6.16).
//!
//! The PY32F021's (PY32F021 Reference Manual (Chinese) V0.5 chapter 8) is the
//! PY32F031's without the LSE.
//!
//! The PY32F032's (PY32F032 Reference Manual (Chinese) V0.3 chapter 8) is the
//! PY32F031's but for this:
//!
//! - RCC_ICSCR has other fields, and the HSI other frequencies: 8, 24, 32, 48,
//!   64 and 72 MHz, of which version A of the chip has the first alone. It
//!   keeps the register through a system reset.
//! - The PLL multiplies by 2 to 18, to 48 to 144 MHz (PY32F032 Datasheet V0.11
//!   table 5-20), and PLLDIV halves it for the system clock.
//! - The drives of the HSE's and the LSE's crystals at 00 are the weakest, not
//!   off, and MCO divides by up to 256.
//! - Stop mode may start from any system clock (table 6-3).
//! - A system reset leaves LSION (section 8.7.19).
//! - TIM1 and TIM17 can run on the PLL (see [`pll_timers`]).
//!
//! What the PY32F032 has besides, and the model refuses: HSIKERON, which keeps
//! the HSI on in Stop mode, the RTC's clock as the HSE divided by 8 or 32,
//! IWDGSEL, and another clock of the ADC than SYSCLK in RCC_CCIPR.
//! Its BORRSTF reads 0. Section 8.7.19 has it set after power-on in its table
//! of bits, and not in the register's reset value.
// TODO: check BORRSTF on hardware.
// TODO: check on hardware what of HSIDIV and the clock security systems works
// on the PY32F040-E, and what RCC_APBENR2 is after reset.

use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::sim::{Rate, Time};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::bypass::{self, Bypass};
use microsim_stm32::crystal::{self, Accepts};
use microsim_stm32::gate::{self, Gate};
use microsim_stm32::hsi::Hsi;
use microsim_stm32::mco::{self, Output};
use microsim_stm32::oscillator::{Oscillator, Requester};
use microsim_stm32::peripheral_reset::{AHBRSTR, APBRSTR1, APBRSTR2, IOPRSTR, PeripheralResets};
use microsim_stm32::rcc::{RtcClock, RtcDomain, lanes};
use microsim_stm32::{Context, Direction, ModelledRegister, Names, PeripheralDescription, Shared};

use self::calibration::Calibration;
use crate::{Description, syscfg};

const CR: u32 = 0x00;
const ICSCR: u32 = 0x04;
const CFGR: u32 = 0x08;
const PLLCFGR: u32 = 0x0C;
const ECSCR: u32 = 0x10;
const CIER: u32 = 0x18;
const CIFR: u32 = 0x1C;
const CICR: u32 = 0x20;
const AHBENR: u32 = 0x38;
const CCIPR: u32 = 0x54;
const BDCR: u32 = 0x5C;
const CSR: u32 = 0x60;

// RCC_CR, section 8.6.1.
const HSION: u32 = 1 << 8;
const HSIRDY: u32 = 1 << 10;
/// PY32F032 Reference Manual (Chinese) V0.3 section 8.7.1.
const HSIKERON: u32 = 1 << 6;
const HSIDIV: u32 = 0b111 << 11;
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
const HSEBYP: u32 = 1 << 18;
const CSSON: u32 = 1 << 19;
const PLLON: u32 = 1 << 24;
const PLLRDY: u32 = 1 << 25;
/// The divider of the ADC's clock: PY32F040 Reference Manual V0.2 section
/// 8.5.1.
const ADC_DIV: u32 = 0b11 << 21;
/// The signals with the bits of ADC_DIV, for the ADC.
pub(crate) const ADC_DIVIDER: [&str; 2] = ["RCC_ADC_DIV0", "RCC_ADC_DIV1"];
const CR_BITS: u32 = HSION | HSIRDY | HSIDIV | HSEON | HSERDY | HSEBYP | CSSON | PLLON | PLLRDY;

// RCC_ICSCR, section 8.6.2.
const LSI_STARTUP: u32 = 0b11 << 26;
/// LSI_TRIM after reset, in bits 16 up.
const LSI_TRIM_RESET: u32 = 0x0FF << 16;

/// The fields of RCC_ICSCR.
#[derive(Clone, Copy)]
struct Icscr {
    /// The HSI's trim, and the part of it whose steps change the HSI's
    /// frequency.
    hsi_trim: u32,
    hsi_steps: u32,
    hsi_fs: u32,
    lsi_trim: u32,
    lsi_startup: u32,
}

impl Icscr {
    /// The factory's word with the LSI's trim, or [`LSI_TRIM_RESET`] without
    /// one, in LSI_TRIM's place.
    fn lsi_trim_of(&self, word: Option<u32>) -> u32 {
        word.unwrap_or(LSI_TRIM_RESET >> 16) << self.lsi_trim.trailing_zeros() & self.lsi_trim
    }
}

/// Section 8.6.2: HSI_TRIM, HSI_FS, LSI_TRIM and LSI_STARTUP.
const ICSCR_FIELDS: Icscr = Icscr {
    hsi_trim: 0x1FFF,
    hsi_steps: 0x1FFF,
    hsi_fs: 0b111 << 13,
    lsi_trim: 0x1FF << 16,
    lsi_startup: LSI_STARTUP,
};

/// The PY32F032's: PY32F032 Reference Manual (Chinese) V0.3 section 8.7.2. The
/// HSI's trim is HSI_TC_TRIMCR, for the temperature, and HSI_ABS_TRIMCR.
const F032_ICSCR_FIELDS: Icscr = Icscr {
    hsi_trim: 0xFFFF,
    hsi_steps: 0x0FFF,
    hsi_fs: 0b111 << 16,
    lsi_trim: 0x1FF << 19,
    lsi_startup: 0,
};

// RCC_CFGR, section 8.6.3.
const SW: u32 = 0b111;
const SWS: u32 = 0b111 << 3;
const HPRE: u32 = 0b1111 << 8;
const PPRE: u32 = 0b111 << 12;
/// Bit 27 is the PY32F040's alone.
const MCOSEL: u32 = 0b1111 << 24;
/// Bit 31 is the PY32F032's alone.
const MCOPRE: u32 = 0b1111 << 28;
/// The highest bit of MCOPRE.
const MCOPRE_3: u32 = 1 << 31;
const MCO: u32 = MCOPRE | MCOSEL;
/// The highest bit of MCOSEL.
const MCOSEL_3: u32 = 1 << 27;
/// SW's and SWS's values.
const HSISYS: u32 = 0;
const HSE: u32 = 1;
const PLL: u32 = 2;
const LSI: u32 = 3;
const LSE: u32 = 4;

/// What reports an access that [`Rcc::resets_write`] rules out.
const RESET_ACCESS: &str =
    "a peripheral accessed too soon after its reset for the APB prescaler (RCC_CFGR PPRE)";

/// RCC_PLLCFGR's one bit, section 8.6.4: 0 for the HSI, 1 for the HSE.
const PLLSRC: u32 = 1;
/// The PY32F040's: PY32F040 Reference Manual V0.2 section 8.5.4. PLLSRC is 10
/// for the HSI and 11 for the HSE, and PLLMUL 00 for x2 and 01 for x3.
const F040_PLLSRC: u32 = 0b11;
const PLLMUL: u32 = 0b11 << 2;
/// The PY32F032's: PY32F032 Reference Manual (Chinese) V0.3 section 8.7.4. n is
/// for x(n + 2), up to x18.
const F032_PLLMUL: u32 = 0b1_1111 << 2;
/// RCC_CR's PLLDIV, section 8.7.1 of the same: SYSCLK is half the PLL.
const PLLDIV: u32 = 1 << 26;
/// The PLL's output on the PY32F032: PY32F032 Datasheet V0.11 table 5-20.
const F032_PLL_HZ: RangeInclusive<u64> = 48_000_000..=144_000_000;

// RCC_ECSCR, section 8.6.5.
const HSE_FREQ: u32 = 0b11 << 2;
const LSE_DRIVER: u32 = 0b11 << 16;
/// PY32F002B Reference Manual V1.0 section 8.6.4.
const LSE_STARTUP: u32 = 0b11 << 20;
/// PY32F040 Reference Manual V0.2 section 8.5.5.
const HSE_DRV: u32 = 0b11;
const HSE_STARTUP: u32 = 0b11 << 3;
/// PY32F032 Reference Manual (Chinese) V0.3 section 8.7.5: the same choice as
/// HSE_STARTUP, and the switch of a filter against glitches, which the model
/// has none of.
const HSE_RDYSEL: u32 = 0b11 << 2;
const HSE_FILT_ENB: u32 = 1 << 4;
/// RCC_ECSCR after reset.
// TODO: measure on hardware. Section 8.6.5 gives this, the weak drive, but its
// table of bits gives LSE_DRIVER "0x10", and Puya's SVD the register 0.
const ECSCR_RESET: u32 = 0x0001_0000;
/// The same on the PY32F040. Puya's SVD gives 0.
const F040_ECSCR_RESET: u32 = 0x0003_0003;

// RCC_CIER, RCC_CIFR and RCC_CICR share their bits, sections 8.6.6 to 8.6.8.
const LSIRDYF: u32 = 1 << 0;
const LSERDYF: u32 = 1 << 1;
const HSIRDYF: u32 = 1 << 3;
const HSERDYF: u32 = 1 << 4;
const PLLRDYF: u32 = 1 << 5;
const READY_FLAGS: u32 = LSIRDYF | LSERDYF | HSIRDYF | HSERDYF | PLLRDYF;
/// RCC_CIFR's CSSF and LSECSSF, and what clears them in RCC_CICR.
const CSSC: u32 = 1 << 8;
const LSECSSC: u32 = 1 << 9;

/// RCC_APBENR1 of the PY32F040-E has TIMDIV_EN: PY32F040-E Reference Manual
/// V0.2 section 8.5.15.
const APBENR1: u32 = 0x3C;
const TIMDIV_EN: u32 = 1 << 10;

/// RCC_AHBENR's FLASHEN and SRAMEN, section 8.6.14, which act in sleep mode
/// only.
const SLEEP_ENABLES: u32 = 0b11 << 8;

// RCC_CCIPR, section 8.6.17.
/// The PY32F032's ADCSEL: PY32F032 Reference Manual (Chinese) V0.3 section
/// 8.7.17.
const F032_CLOCKS: u32 = 0b11 << 30;
/// The LPTIM's clock.
pub(crate) const LPTIMSEL: u32 = 0b11 << 18;
/// LPTIMSEL for the LSI and for the LSE. 0 is PCLK.
pub(crate) const LPTIM_LSI: u32 = 0b01 << 18;
pub(crate) const LPTIM_LSE: u32 = 0b11 << 18;
/// How far below [`LPTIMSEL`] the PY32F032 has LPTIM1SEL: PY32F032 Reference
/// Manual (Chinese) V0.3 section 8.7.17.
const F032_LPTIMSEL_SHIFT: u32 = 2;
/// COMP1SEL and COMP2SEL, and the PY32F07x's COMP3SEL (PY32F07X Reference
/// Manual V0.2 section 8.5.17): the comparators' clocks are the LSC and not
/// PCLK.
pub(crate) const COMPSEL: [u32; 3] = [1 << 8, 1 << 9, 1 << 10];
/// The clock of the voltage detector's filter is the LSC and not PCLK.
pub(crate) const PVDSEL: u32 = 1 << 7;
/// The clock of the PY32F072's CAN controller is the HSE and not the PLL's:
/// PY32F07X Reference Manual V0.2 section 8.5.17.
pub(crate) const CANSEL: u32 = 1 << 6;
/// The PY32F031's timers run on PCLK, and not on twice PCLK: PY32F031 Reference
/// Manual V0.6 section 8.6.17.
const TIMCLKCTRL: u32 = 1 << 0;

// RCC_BDCR, section 8.6.18.
const LSEON: u32 = 1 << 0;
const LSERDY: u32 = 1 << 1;
const LSEBYP: u32 = 1 << 2;
const LSECSSON: u32 = 1 << 5;
const LSECSSD: u32 = 1 << 6;
/// fLSE_ext, the frequencies that a bypassed LSE takes: Datasheet V1.8 table
/// 5-12 and those of the other chips.
const LSE_BYPASS_HZ: RangeInclusive<u64> = 0..=1_000_000;
const RTCSEL: u32 = 0b11 << 8;
const RTCSEL_LSE: u32 = 0b01 << 8;
const RTCSEL_LSI: u32 = 0b10 << 8;
const RTCSEL_HSE: u32 = 0b11 << 8;
const RTCEN: u32 = 1 << 15;
/// RCC_AHBRSTR, of the PY32F002B and the PY32F002B-C: section 8.6.9 of both
/// manuals.
const FLASHRST: u32 = 1 << 8;
const BDRST: u32 = 1 << 16;
const LSCOEN: u32 = 1 << 24;
const LSCOSEL: u32 = 1 << 25;
/// The clock of the PY32F032's IWDG is the LSE: PY32F032 Reference Manual
/// (Chinese) V0.3 section 8.7.18.
const IWDGSEL: u32 = 1 << 30;
/// The PY32F032's divider of the HSE for the RTC, by 128 at 01: the same.
const RTC_HSEDIV: u32 = 0b11 << 10;
const RTC_HSEDIV_128: u32 = 0b01 << 10;
const BDCR_BITS: u32 =
    LSEON | LSERDY | LSEBYP | LSECSSON | LSECSSD | RTCSEL | RTCEN | BDRST | LSCOEN | LSCOSEL;

// RCC_CSR, section 8.6.19.
const LSION: u32 = 1 << 0;
const LSIRDY: u32 = 1 << 1;
const NRST_FLTDIS: u32 = 1 << 8;
const RMVF: u32 = 1 << 23;
const OBLRSTF: u32 = 1 << 25;
const PINRSTF: u32 = 1 << 26;
const PWRRSTF: u32 = 1 << 27;
const SFTRSTF: u32 = 1 << 28;
const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;
/// The reset flags, OBLRSTF to WWDGRSTF.
const RESET_FLAGS: u32 = 0b11_1111 << 25;

/// The HSI's frequencies, by HSI_FS (section 8.6.2). The last is the
/// PY32F002B-C's alone: PY32F002B-C Reference Manual V1.0 section 8.6.2. See
/// `Traits::hsi_index` for the values that a chip does not have.
pub const HSI: [u64; 6] = [4_000_000, 8_000_000, 16_000_000, 22_120_000, 24_000_000, 48_000_000];

/// The PY32F032's, and the HSI_FS of each: PY32F032 Reference Manual (Chinese)
/// V0.3 section 8.7.2.
pub const F032_HSI: [u64; 6] =
    [8_000_000, 24_000_000, 32_000_000, 48_000_000, 64_000_000, 72_000_000];
const F032_HSI_FS: [u32; 6] = [0b000, 0b010, 0b011, 0b100, 0b110, 0b111];

/// The factory configuration that RCC uses: the trim of the HSI for each of
/// its frequencies, with the HSI_FS that selects it. Section 4.5, table 4-4.
///
/// Each chip has its own. No document gives a typical one, so these have the
/// reset value of HSI_TRIM (section 8.6.2).
pub const FACTORY: [(u32, u32); 5] = [
    (0x1FFF_0F00, 0x0000_10FF),
    (0x1FFF_0F04, 0x0000_30FF),
    (0x1FFF_0F08, 0x0000_50FF),
    (0x1FFF_0F0C, 0x0000_70FF),
    (0x1FFF_0F10, 0x0000_90FF),
];

/// The factory's trim of the LSI at 32.768 kHz, which has LSI_TRIM's reset
/// value too. Section 8.6.2 gives its address, which table 4-4 has as reserved.
/// Puya's start-up code copies it to RCC_ICSCR.
pub const LSI_FACTORY: (u32, u32) = (0x1FFF_0FA4, LSI_TRIM_RESET >> 16);

/// The factory configuration that RCC uses on the PY32F002B: the trim of the
/// HSI at 24 MHz, with its HSI_FS, and that of the LSI at 32.768 kHz. PY32F002B
/// Reference Manual V1.0 sections 4.5.1 and 4.5.8.
///
/// These have the reset values of HSI_TRIM and LSI_TRIM too.
// Section 4.5.1 draws HSI_FS in bits 16 to 18. Puya's start-up code copies bits
// 0 to 15 to RCC_ICSCR, which has it in bits 13 to 15, and the PY32F002B-C
// Reference Manual V1.0 section 4.5.1 draws it there.
// TODO: check on hardware.
pub const F002B_FACTORY: [(u32, u32); 2] =
    [(0x1FFF_0100, 0b100 << 13 | 0x10FF), (0x1FFF_0144, LSI_TRIM_RESET >> 16)];

/// The factory configuration that RCC uses on the PY32F002B-C.
///
/// It is the trims of the HSI at 4, 8, 24 and 48 MHz, with their HSI_FS, and
/// that of the LSI at 32.768 kHz: PY32F002B-C Reference Manual V1.0 sections
/// 4.5.1 and 4.5.7. These have the reset values of HSI_TRIM and LSI_TRIM too.
// Table 4-5 has the word at 0x1FFF_0144 as reserved, and a trim of the LSI with
// its complement at 0x1FFF_01A4. Sections 4.5.7 and 8.6.2 have firmware copy it
// from 0x1FFF_0144.
// TODO: check on hardware which of the two it is.
pub const F002B_C_FACTORY: [(u32, u32); 5] = [
    (0x1FFF_0108, 0x10FF),
    (0x1FFF_010C, 0b001 << 13 | 0x10FF),
    (0x1FFF_0100, 0b100 << 13 | 0x10FF),
    (0x1FFF_0104, 0b101 << 13 | 0x10FF),
    (0x1FFF_0144, LSI_TRIM_RESET >> 16),
];

/// The same on the PY32L020: the trims of the HSI at 24 and 48 MHz and that of
/// the LSI. PY32L020 Reference Manual V1.3 table 4-5 and section 8.6.2.
// Table 4-5 has the word at 0x1FFF_0144 as reserved here too.
pub const L020_FACTORY: [(u32, u32); 3] =
    [F002B_C_FACTORY[2], F002B_C_FACTORY[3], F002B_C_FACTORY[4]];

/// The factory configuration that RCC uses on the PY32F040.
///
/// It is the trims of the HSI at 4, 8, 16, 22.12 and 24 MHz, with their HSI_FS,
/// and that of the LSI at 32.768 kHz: PY32F040 Reference Manual V0.2 table 4-4
/// and section 8.5.2. These have the reset values of HSI_TRIM and LSI_TRIM too.
// Section 8.5.2 lists the HSI's addresses in the reverse order. The Chinese
// manual V0.4 has the table's order in its section 8.5.2 too. Section 4.4.1
// draws HSI_FS in bits 16 to 18. Puya's flash loader for the chip copies the
// words to RCC_ICSCR, which has it in bits 13 to 15.
pub const F040_FACTORY: [(u32, u32); 6] = [
    (0x1FFF_3200, 0x1080),
    (0x1FFF_3208, 0b001 << 13 | 0x1080),
    (0x1FFF_3210, 0b010 << 13 | 0x1080),
    (0x1FFF_3218, 0b011 << 13 | 0x1080),
    (0x1FFF_3220, 0b100 << 13 | 0x1080),
    (0x1FFF_3348, LSI_TRIM_RESET >> 16),
];

/// The factory configuration that RCC uses on the PY32F031.
///
/// It is the trims of the HSI at 4, 8, 16, 22.12 and 24 MHz, with their HSI_FS,
/// and that of the LSI at 32.768 kHz: PY32F031 Reference Manual V0.6 table 4-4
/// and section 8.6.2. These have the reset values of HSI_TRIM and LSI_TRIM too.
// Section 4.5.1 draws HSI_FS in bits 16 to 18. Puya's HAL copies the words to
// RCC_ICSCR, which has it in bits 13 to 15.
pub const F031_FACTORY: [(u32, u32); 6] = [
    (FACTORY[0].0, 0x1100),
    (FACTORY[1].0, 0b001 << 13 | 0x1100),
    (FACTORY[2].0, 0b010 << 13 | 0x1100),
    (FACTORY[3].0, 0b011 << 13 | 0x1100),
    (FACTORY[4].0, 0b100 << 13 | 0x1100),
    (0x1FFF_0FB0, 0x100),
];

/// The factory configuration that RCC uses on the PY32F032.
///
/// It is the trims of the HSI at 8, 24, 32, 48, 64 and 72 MHz, with their
/// HSI_FS, and that of the LSI at 32.768 kHz: PY32F032 Reference Manual
/// (Chinese) V0.3 section 8.7.2. These have the reset values of the trims too.
pub const F032_FACTORY: [(u32, u32); 7] = [
    (0x1FFF_1100, 0x8200),
    (0x1FFF_110C, 0b010 << 16 | 0x8200),
    (0x1FFF_1108, 0b011 << 16 | 0x8200),
    (0x1FFF_1110, 0b100 << 16 | 0x8200),
    (0x1FFF_1114, 0b110 << 16 | 0x8200),
    (0x1FFF_1118, 0b111 << 16 | 0x8200),
    (0x1FFF_109C, 0x100),
];

/// How far HSI_TRIM may be from the factory's trim, in thousandths of the HSI's
/// frequency: as far as the HSI drifts over temperature (Datasheet V1.8 table
/// 5-15 and PY32F040 Datasheet V1.1 table 5-16), which is what trimming is for.
const MAX_TRIM: i64 = 40;

/// The typical LSI, for tests of a peripheral on its own: Datasheet V1.8
/// table 5-16.
#[cfg(test)]
pub(crate) const TEST_LSI: microsim_stm32::lsi::Lsi =
    microsim_stm32::lsi::Lsi { hz: 32_768, start_up: Time::from_us(150) };

/// The clock output.
pub const SIGNALS: &[(&str, Direction)] = &[("MCO", Direction::Out)];

/// The registers the model implements. The enable registers are the gates',
/// but AHBENR has more.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "PLLCFGR", offset: PLLCFGR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: CR, reset: Some(HSION) },
    // The model has the hardware load the factory's trim.
    ModelledRegister { name: "ICSCR", offset: ICSCR, reset: None },
    ModelledRegister { name: "CFGR", offset: CFGR, reset: Some(0) },
    ModelledRegister { name: "ECSCR", offset: ECSCR, reset: Some(ECSCR_RESET) },
    ModelledRegister { name: "CIER", offset: CIER, reset: Some(0) },
    ModelledRegister { name: "CIFR", offset: CIFR, reset: Some(0) },
    ModelledRegister { name: "CICR", offset: CICR, reset: Some(0) },
    ModelledRegister { name: "IOPRSTR", offset: IOPRSTR, reset: Some(0) },
    ModelledRegister { name: "AHBRSTR", offset: AHBRSTR, reset: Some(0) },
    ModelledRegister { name: "APBRSTR1", offset: APBRSTR1, reset: Some(0) },
    ModelledRegister { name: "APBRSTR2", offset: APBRSTR2, reset: Some(0) },
    ModelledRegister { name: "AHBENR", offset: AHBENR, reset: Some(SLEEP_ENABLES) },
    ModelledRegister { name: "CCIPR", offset: CCIPR, reset: Some(0) },
    ModelledRegister { name: "BDCR", offset: BDCR, reset: Some(0) },
    // The manual gives 0, without the flag of the reset itself.
    ModelledRegister { name: "CSR", offset: CSR, reset: None },
];

/// The registers of RCC on the PY32F003, which has no RCC_PLLCFGR.
pub const F003_REGISTERS: &[ModelledRegister] = REGISTERS.split_at(1).1;

/// The registers of RCC on the PY32F040.
pub const F040_REGISTERS: &[ModelledRegister] = &{
    let mut registers = [REGISTERS[0]; REGISTERS.len()];
    let mut index = 0;
    while index < registers.len() {
        registers[index] = REGISTERS[index];
        if registers[index].offset == ECSCR {
            registers[index].reset = Some(F040_ECSCR_RESET);
        }
        index += 1;
    }
    registers
};

/// The registers of RCC on the PY32F032.
pub const F032_REGISTERS: &[ModelledRegister] = &{
    let mut registers = [REGISTERS[0]; REGISTERS.len()];
    let mut index = 0;
    while index < registers.len() {
        registers[index] = REGISTERS[index];
        match registers[index].offset {
            ECSCR => registers[index].reset = Some(0),
            // PY32F032 Reference Manual (Chinese) V0.3 section 8.7.2.
            ICSCR => registers[index].reset = Some(0x0800_8200),
            _ => {}
        }
        index += 1;
    }
    registers
};

/// What the PLL runs from.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PllSource {
    None,
    Hsi,
    Hse,
}

/// What RCC on a chip of the series has that differs from the PY32F030's.
#[derive(Clone)]
struct Traits {
    /// Whether there is a PLL, with RCC_PLLCFGR.
    pll: bool,
    /// The chip has the PY32F040's fields: ADC_DIV in RCC_CR, the fourth bit of
    /// MCOSEL, PLLMUL and a PLLSRC of two bits, and the HSE's drive and
    /// start-up count in place of HSE_FREQ.
    f040: bool,
    /// Of those, the chip has the PY32F030's PLLSRC and no ADC_DIV. It has
    /// TIMCLKCTRL, and always gives the LCD controller its LSC.
    f031: bool,
    /// The chip has the PY32F032's fields too: PLLDIV, a PLLMUL of five bits,
    /// the fourth bit of MCOPRE, HSE_RDYSEL and LPTIM1SEL, and drives that are
    /// valid at 00.
    f032: bool,
    /// The fields of RCC_ICSCR.
    icscr: Icscr,
    /// The bits of RCC_ECSCR, and its reset value.
    ecscr: (u32, u32),
    /// How much a step of HSI_TRIM changes the HSI, in thousandths.
    trim_step: i64,
    /// Only a power reset puts RCC_ICSCR back.
    keeps_icscr: bool,
    /// Bits that are reserved, by register.
    reserved: &'static [(u32, u32)],
    /// Values that are reserved: the register, the field and its value.
    reserved_values: &'static [(u32, u32, u32)],
    /// The typical start-up time of an HSE crystal of a frequency.
    hse_start_up: fn(u64) -> Time,
    /// fHSE_ext, the frequencies that a bypassed HSE takes.
    hse_bypass: RangeInclusive<u64>,
    /// The HSE is a clock on a pin that HSEEN, in HSEBYP's place, switches on.
    hse_is_external: bool,
    /// The frequencies of the HSI, and the HSI_FS that selects each.
    hsi: ([u64; 6], [u32; 6]),
    /// The factory's word with the trim of the HSI for each of those, and
    /// which of them the chip starts at.
    hsi_words: [Option<u32>; 6],
    hsi_at_reset: usize,
    /// The values of HSI_FS above 100 are 4 MHz too.
    hsi_has_4_mhz_above: bool,
    /// The factory's word with LSI_TRIM's value at power-on.
    lsi_word: Option<u32>,
    /// The typical start-up time of an LSE crystal by LSE_DRIVER.
    lse_start_up: [fn(u64) -> Time; 4],
    /// What goes on with the LSI as the LSE fails.
    lse_failure: LseFailure,
    /// The hardware sets RCC_CSR's LSION as it switches the LSI on, for a
    /// hardware watchdog or with LSECSSON.
    sets_lsion: bool,
    /// Only a power reset clears LSION.
    keeps_lsion: bool,
    /// PWR_CR1's DBP has to be set for a write to RCC_BDCR.
    bdcr_needs_dbp: bool,
    /// How far above [`COMPSEL`] RCC_CCIPR has COMP1SEL and COMP2SEL.
    compsel_shift: u32,
    /// Puya's application note AN1065 is about the chip.
    an1065: bool,
    /// A peripheral on a divided PCLK takes no access for a time after its
    /// reset.
    settles_after_reset: bool,
    /// RCC_AHBRSTR has FLASHRST.
    resets_flash: bool,
    /// RCC_APBENR1 has TIMDIV_EN.
    divides_timers: bool,
    /// Stop mode may start with the LSI or the LSE as the system clock.
    stops_on_low_speed: bool,
    /// Stop mode needs the HSI as the system clock, and the PLL off.
    stops_on_hsi: bool,
    stops_without_pll: bool,
    /// Bits that Puya's sources disagree on, by register, and the fault of
    /// setting one.
    disputed: &'static [(u32, u32, &'static str)],
}

/// What the manual has go on with the LSI as the LSE fails with LSECSSON set.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LseFailure {
    /// It does not say.
    Nothing,
    SysClk,
    /// The LPTIM too, which has no model.
    SysClkAndRtc,
}

const F030: Traits = Traits {
    pll: true,
    f040: false,
    f031: false,
    f032: false,
    icscr: ICSCR_FIELDS,
    ecscr: (HSE_FREQ | LSE_DRIVER, ECSCR_RESET),
    trim_step: 1,
    keeps_icscr: true,
    reserved: &[],
    reserved_values: &[],
    // Datasheet V1.8 table 5-13. PY32F003 Datasheet V1.9 table 5-12 says the
    // same.
    hse_start_up: |hz| hse_start_up(hz, 32_000_000),
    // Datasheet V1.8 table 5-11.
    hse_bypass: 0..=32_000_000,
    hse_is_external: false,
    hsi: (HSI, [0, 1, 2, 3, 4, 5]),
    hsi_words: [
        Some(FACTORY[0].0),
        Some(FACTORY[1].0),
        Some(FACTORY[2].0),
        Some(FACTORY[3].0),
        Some(FACTORY[4].0),
        None,
    ],
    hsi_at_reset: 1,
    hsi_has_4_mhz_above: true,
    lsi_word: Some(LSI_FACTORY.0),
    // Datasheet V1.8 table 5-14, which gives one for any drive.
    lse_start_up: [|_| Time::from_secs(3); 4],
    lse_failure: LseFailure::Nothing,
    sets_lsion: true,
    keeps_lsion: false,
    bdcr_needs_dbp: true,
    compsel_shift: 0,
    an1065: true,
    settles_after_reset: true,
    resets_flash: false,
    divides_timers: false,
    stops_on_low_speed: false,
    stops_on_hsi: false,
    stops_without_pll: true,
    disputed: &[],
};

/// The PY32F003 has no PLL, no LSE and no HSIDIV: PY32F003 Reference Manual
/// V1.5 sections 8.6.1 to 8.6.17.
///
/// Puya's SVD of it has the LSE's bits and HSIDIV, and tables 3-2 and 3-5 of
/// the PY32F003 Datasheet V1.9 have the LSE's pins. The model goes by the
/// manual.
// TODO: try the LSE and HSIDIV on hardware.
const F003: Traits = Traits {
    pll: false,
    reserved: &[
        (CR, HSIDIV | PLLON),
        (ECSCR, LSE_DRIVER),
        (CIER, LSERDYF | PLLRDYF),
        (CICR, LSERDYF | PLLRDYF | LSECSSC),
        (BDCR, LSEON | LSEBYP | LSECSSON | LSCOSEL),
    ],
    reserved_values: &[
        (CFGR, SW, PLL),
        (CFGR, SW, LSE),
        (CFGR, MCOSEL, 0b101 << 24),
        (CFGR, MCOSEL, 0b111 << 24),
        (CCIPR, LPTIMSEL, LPTIM_LSE),
        (BDCR, RTCSEL, RTCSEL_LSE),
    ],
    // PY32F003 Datasheet V1.9 table 5-11.
    hse_bypass: 1_000_000..=32_000_000,
    ..F030
};

/// The PY32F002A lacks what the PY32F003 does, the RTC with its clocks and the
/// voltage detector: PY32F002A Reference Manual V1.4 sections 8.5.1 to 8.5.17.
///
/// Of RCC_BDCR it only has LSCOEN.
const F002A: Traits = Traits {
    pll: false,
    reserved: &[
        (CR, HSIDIV | PLLON),
        (ECSCR, LSE_DRIVER),
        (CIER, LSERDYF | PLLRDYF),
        (CICR, LSERDYF | PLLRDYF | LSECSSC),
        (CCIPR, PVDSEL),
        (BDCR, !LSCOEN),
    ],
    reserved_values: &[
        (CFGR, SW, PLL),
        (CFGR, SW, LSE),
        (CFGR, MCOSEL, 0b010 << 24),
        (CFGR, MCOSEL, 0b101 << 24),
        (CFGR, MCOSEL, 0b111 << 24),
        (CCIPR, LPTIMSEL, LPTIM_LSE),
    ],
    // PY32F002A Datasheet V0.2 table 5-12.
    hse_start_up: |hz| hse_start_up(hz, 24_000_000),
    // The same, table 5-11.
    hse_bypass: 0..=24_000_000,
    ..F030
};

/// The PY32F002B: PY32F002B Reference Manual V1.0 sections 8.6.1 to 8.6.17.
const F002B: Traits = Traits {
    resets_flash: true,
    pll: false,
    ecscr: (LSE_STARTUP | LSE_DRIVER, ECSCR_RESET),
    reserved: &[
        (CR, HSEON | HSERDY | CSSON | PLLON | PLLRDY),
        (CIER, HSERDYF | PLLRDYF),
        (CICR, HSERDYF | PLLRDYF | CSSC),
        (CCIPR, PVDSEL),
        (BDCR, RTCSEL | RTCEN | BDRST),
    ],
    reserved_values: &[(CFGR, SW, PLL), (CFGR, MCOSEL, 0b010 << 24), (CFGR, MCOSEL, 0b101 << 24)],
    // PY32F002B Datasheet V1.8 table 5-11.
    hse_bypass: 1_000_000..=32_000_000,
    hse_is_external: true,
    hsi_words: [None, None, None, None, Some(F002B_FACTORY[0].0), None],
    hsi_at_reset: 4,
    hsi_has_4_mhz_above: false,
    lsi_word: Some(F002B_FACTORY[1].0),
    // The same, table 5-13.
    lse_start_up: [
        |_| Time::from_ms(280),
        |_| Time::from_ms(280),
        |_| Time::from_ms(420),
        |_| Time::from_ms(300),
    ],
    // PY32F002B Reference Manual V1.0 section 8.3.
    lse_failure: LseFailure::SysClk,
    bdcr_needs_dbp: false,
    compsel_shift: 2,
    an1065: false,
    settles_after_reset: false,
    ..F030
};

/// The PY32F002B-C: PY32F002B-C Reference Manual V1.0 sections 8.6.1 to 8.6.18.
/// Its Datasheet V1.1 has the same clock on PA6 in table 5-11 and the same LSE
/// in table 5-13.
const F002B_C: Traits = Traits {
    hsi_words: [
        Some(F002B_C_FACTORY[0].0),
        Some(F002B_C_FACTORY[1].0),
        None,
        None,
        Some(F002B_C_FACTORY[2].0),
        Some(F002B_C_FACTORY[3].0),
    ],
    lsi_word: Some(F002B_C_FACTORY[4].0),
    ..F002B
};

/// The PY32L020: PY32L020 Reference Manual V1.3 section 8.6.2 reserves HSI_FS
/// at 000 and 001.
const L020: Traits = Traits {
    hsi_words: [None, None, None, None, Some(L020_FACTORY[0].0), Some(L020_FACTORY[1].0)],
    ..F002B_C
};

/// The PY32F040: PY32F040 Reference Manual V0.2 sections 8.5.1 to 8.5.19.
const F040: Traits = Traits {
    f040: true,
    ecscr: (LSE_STARTUP | LSE_DRIVER | HSE_STARTUP | HSE_DRV, F040_ECSCR_RESET),
    // Section 8.5.2: "about 0.2%".
    trim_step: 2,
    // Section 8.1.2: "This register will be reset when the system is reset."
    keeps_icscr: false,
    reserved: &[(ICSCR, LSI_STARTUP)],
    // PY32F040 Datasheet V1.1 table 5-14, with HSE_STARTUP at 00: 1.8 ms at
    // 4 MHz and 2 ms at 32 MHz. The frequencies between them are on a line, as
    // for the PY32F030.
    hse_start_up: |hz| {
        Time::from_ns(1_800_000 + 200_000 * hz.saturating_sub(4_000_000) / 28_000_000)
    },
    // The same, table 5-12.
    hse_bypass: 1_000_000..=32_000_000,
    hsi_words: [
        Some(F040_FACTORY[0].0),
        Some(F040_FACTORY[1].0),
        Some(F040_FACTORY[2].0),
        Some(F040_FACTORY[3].0),
        Some(F040_FACTORY[4].0),
        None,
    ],
    lsi_word: Some(F040_FACTORY[5].0),
    an1065: false,
    stops_without_pll: false,
    // Section 8.3.1.2.
    lse_failure: LseFailure::SysClkAndRtc,
    // Section 8.5.19: "Hardware enable for analog LSI", without a word on the
    // bit.
    sets_lsion: false,
    // The start-up time of the LSE is the PY32F030's: table 5-15.
    ..F030
};

/// The PY32F040-E: PY32F040-E Reference Manual V0.2 sections 8.5.1 to 8.5.19.
///
/// Its Datasheet V1.2 has the HSE, the LSE and the PLL of the PY32F040, in
/// tables 5-12 to 5-18. AN1034E is not about it.
const F040_E: Traits = Traits {
    settles_after_reset: false,
    divides_timers: true,
    stops_on_hsi: true,
    disputed: &[
        (CR, HSIDIV, "HSIDIV in RCC_CR, which Puya's header for the chip does not have"),
        (CR, CSSON, "CSSON in RCC_CR, which Puya's header for the chip does not have"),
        (BDCR, LSECSSON, "LSECSSON in RCC_BDCR, which Puya's header for the chip does not have"),
    ],
    ..F040
};

/// The PY32F031: PY32F031 Reference Manual V0.6 sections 8.6.1 to 8.6.19. The
/// words of the factory are where the PY32F030 has them.
const F031: Traits = Traits {
    f031: true,
    // Section 8.6.2: "about 0.1%". It also has the HSI at 8 MHz after a system
    // reset.
    trim_step: 1,
    keeps_icscr: false,
    reserved: &[(ICSCR, LSI_STARTUP), (BDCR, LSCOEN)],
    hse_start_up: f031_hse_start_up,
    hsi_words: F030.hsi_words,
    lsi_word: Some(F031_FACTORY[5].0),
    // PY32F031 Datasheet V1.1 table 5-16.
    lse_start_up: [
        |_| Time::from_us(218_300),
        |_| Time::from_us(218_300),
        |_| Time::from_us(234_200),
        |_| Time::from_us(184_700),
    ],
    // Section 8.6.19 leaves LSION out of its table. The model has it as on the
    // PY32F030 and the PY32F032.
    sets_lsion: true,
    stops_on_hsi: true,
    stops_without_pll: true,
    ..F040
};

/// The PY32F021, which has no LSE: PY32F021 Reference Manual (Chinese) V0.5
/// sections 8.6.1 to 8.6.19.
///
/// RCC_ECSCR still has bits 17:16 at 1 after reset, where the PY32F031 has
/// LSE_DRIVER (section 8.6.5).
const F021: Traits = Traits {
    reserved: &[
        (ICSCR, LSI_STARTUP),
        (ECSCR, LSE_DRIVER | LSE_STARTUP),
        (CIER, LSERDYF),
        (CICR, LSERDYF | LSECSSC),
        (BDCR, LSEON | LSEBYP | LSECSSON | LSCOEN | LSCOSEL),
    ],
    reserved_values: &[
        (CFGR, SW, LSE),
        (CFGR, MCOSEL, 0b0111 << 24),
        (CCIPR, LPTIMSEL, LPTIM_LSE),
        (BDCR, RTCSEL, RTCSEL_LSE),
    ],
    // PY32F021 Datasheet (Chinese) V0.5 table 5-12: 1.6 ms at 4 MHz and 0.3 ms
    // at 32 MHz, with HSE_STARTUP at 00. The frequencies between them are on a
    // line, as for the PY32F030.
    hse_start_up: |hz| {
        Time::from_ns(
            1_600_000 - 1_300_000 * (hz.clamp(4_000_000, 32_000_000) - 4_000_000) / 28_000_000,
        )
    },
    ..F031
};

/// The PY32F032: PY32F032 Reference Manual (Chinese) V0.3 sections 8.7.1 to
/// 8.7.19.
const F032: Traits = Traits {
    f032: true,
    icscr: F032_ICSCR_FIELDS,
    ecscr: (LSE_STARTUP | LSE_DRIVER | HSE_FILT_ENB | HSE_RDYSEL | HSE_DRV, 0),
    // Section 8.7.2: "reset by POR/BOR".
    keeps_icscr: true,
    reserved: &[(BDCR, LSCOEN)],
    hse_start_up: f032_hse_start_up,
    hsi: (F032_HSI, F032_HSI_FS),
    hsi_words: [
        Some(F032_FACTORY[0].0),
        Some(F032_FACTORY[1].0),
        Some(F032_FACTORY[2].0),
        Some(F032_FACTORY[3].0),
        Some(F032_FACTORY[4].0),
        Some(F032_FACTORY[5].0),
    ],
    hsi_at_reset: 0,
    hsi_has_4_mhz_above: false,
    lsi_word: Some(F032_FACTORY[6].0),
    // PY32F032 Datasheet V0.11 table 5-17.
    lse_start_up: [
        |_| Time::from_ms(600),
        |_| Time::from_ms(500),
        |_| Time::from_ms(700),
        |_| Time::from_ms(500),
    ],
    // Section 8.7.19: "Reset by POR (flag bit and LSION)".
    keeps_lsion: true,
    settles_after_reset: false,
    stops_on_low_speed: true,
    stops_on_hsi: false,
    stops_without_pll: false,
    ..F031
};

/// tSU(HSE), typical, on the PY32F032: PY32F032 Datasheet V0.11 table 5-16, for
/// crystals of 4, 8, 16, 24 and 32 MHz, each with one drive. The frequencies
/// between them are on a line, as for the PY32F030.
fn f032_hse_start_up(hz: u64) -> Time {
    const POINTS: [(u64, u64); 5] = [(4, 1_800), (8, 1_900), (16, 400), (24, 550), (32, 450)];
    let hz = hz.clamp(4_000_000, 32_000_000);
    let above = |&&(mhz, _): &&(u64, u64)| hz <= mhz * 1_000_000;
    let next = POINTS[1..].iter().position(|point| above(&point)).expect("it is within") + 1;
    let ((low, from), (high, to)) = (POINTS[next - 1], POINTS[next]);
    let (low, high) = (low * 1_000_000, high * 1_000_000);
    Time::from_us((from * (high - hz) + to * (hz - low)) / (high - low))
}

/// tSU(HSE), typical, on the PY32F031: PY32F031 Datasheet V1.1 table 5-15, for
/// crystals of 8, 16, 24 and 32 MHz, each with one drive.
///
/// The frequencies between them are on a line, as for the PY32F030, and below 8
/// MHz it is that of 8 MHz.
fn f031_hse_start_up(hz: u64) -> Time {
    const POINTS: [u64; 4] = [1_230, 1_670, 350, 330];
    let above = hz.clamp(8_000_000, 32_000_000) - 8_000_000;
    let (index, rest) = ((above / 8_000_000) as usize, above % 8_000_000);
    let next = POINTS[(index + 1).min(3)];
    Time::from_ns((POINTS[index] * (8_000_000 - rest) + next * rest) / 8_000)
}

impl Traits {
    /// The index in [`HSI`] of the frequency that HSI_FS in RCC_ICSCR selects,
    /// if this chip has it.
    fn hsi_index(&self, icscr: u32) -> Option<usize> {
        let hsi_fs = (icscr & self.icscr.hsi_fs) >> self.icscr.hsi_fs.trailing_zeros();
        let hsi_fs = if self.hsi_has_4_mhz_above && hsi_fs > 4 { 0 } else { hsi_fs };
        let index = self.hsi.1.iter().position(|&value| value == hsi_fs)?;
        self.hsi_words[index].map(|_| index)
    }

    /// Refuse a write that changes the register at `offset` from `old` to
    /// `new` where this chip has nothing.
    fn check(&self, offset: u32, old: u32, new: u32) -> Result<(), PeripheralFault> {
        let bits = |&(register, bits): &(u32, u32)| register == offset && (old ^ new) & bits != 0;
        if self.reserved.iter().any(bits) {
            return refused("an RCC bit that is reserved on this chip, but not on the PY32F030");
        }
        let value = |&(register, field, value): &(u32, u32, u32)| {
            register == offset && new & field == value
        };
        let disputed =
            |&&(register, bits, _): &&(u32, u32, _)| register == offset && (old ^ new) & bits != 0;
        if let Some(&(.., what)) = self.disputed.iter().find(disputed) {
            return refused(what);
        }
        if self.reserved_values.iter().any(value) {
            return refused("a clock in an RCC register that the PY32F030 has and this chip not");
        }
        if self.f031 && offset == CR && new & ADC_DIV != 0 {
            return refused(RESERVED);
        }
        if !self.f040
            && (offset == CR && new & ADC_DIV != 0 || offset == CFGR && new & MCOSEL_3 != 0)
        {
            return refused(RESERVED);
        }
        if !self.f032
            && (offset == CR && new & PLLDIV != 0 || offset == CFGR && new & MCOPRE_3 != 0)
        {
            return refused(RESERVED);
        }
        Ok(())
    }
}

/// tSU(HSE), typical, of a crystal of `hz`: 15 ms at 4 MHz and 3 ms at `fast`.
///
/// The datasheets give only these two. The model takes the frequencies between
/// them to be on a line, and has 3 ms above `fast`.
// TODO: measure on hardware: the start-up time of an 8 MHz crystal.
fn hse_start_up(hz: u64, fast: u64) -> Time {
    const SLOW: u64 = 4_000_000;
    let below = fast.saturating_sub(hz);
    Time::from_us(3_000 + 12_000 * below / (fast - SLOW))
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

const RESERVED: &str = "setting a reserved bit in an RCC register";

/// The AHB prescaler's division factor.
fn hpre(cfgr: u32) -> u64 {
    match (cfgr & HPRE) >> 8 {
        0..=7 => 1,
        n @ 8..=11 => 1 << (n - 7),
        n => 1 << (n - 6),
    }
}

/// The APB prescaler's division factor.
fn ppre(cfgr: u32) -> u64 {
    match (cfgr & PPRE) >> 12 {
        0..=3 => 1,
        n => 1 << (n - 3),
    }
}

/// The reset flag that a reset after `cause` sets. Section 7.1.3: a reset
/// inside the chip does not show on NRST, so it does not set PINRSTF.
// TODO: measure on hardware which flags a power-on reset sets.
fn flag(cause: Reset) -> u32 {
    match cause {
        Reset::PowerOn => PWRRSTF,
        Reset::External => PINRSTF,
        Reset::Software => SFTRSTF,
        Reset::Watchdog => IWDGRSTF,
        Reset::WindowWatchdog => WWDGRSTF,
        Reset::OptionBytes => OBLRSTF,
        // No manual gives Standby a flag, which the PY32L090 alone has. No
        // peripheral of the chips asks for another reset, and a brown-out is a
        // power-on reset there.
        _ => 0,
    }
}

/// A clock enable register and the gates behind its bits.
struct Enable {
    offset: u32,
    value: u32,
    gates: Vec<(u32, Gate)>,
}

/// The registers that choose the system clock and its frequency.
#[derive(Clone, Copy)]
struct Tree {
    /// RCC_CR but its ready flags.
    cr: u32,
    icscr: u32,
    /// RCC_CFGR's HPRE, PPRE, MCOSEL and MCOPRE.
    cfgr: u32,
    /// The system clock in use, as SWS shows it.
    sws: u32,
}

pub struct Rcc {
    traits: Traits,
    hsi: Hsi,
    base: u32,
    names: Names,
    tree: Tree,
    /// How often SYSCLK has changed.
    sysclk_changes: u32,
    mco: Output,
    /// The nets of RTCCLK and HSE/32, for TIM14, and of the LSI on the
    /// PY32F032, for TIM16 and TIM17.
    timer_clocks: Vec<Output>,
    /// What drives [`ADC_DIVIDER`], on a chip with ADC_DIV.
    adc_divider: Option<[DriverId; 2]>,
    /// What it has to do with the CTC, on a chip with one.
    calibration: Option<Calibration>,
    /// What drives [`css::FAILURE`].
    failure: syscfg::Output,
    /// RCC_CFGR's SW: the system clock asked for.
    sw: u32,
    pllcfgr: u32,
    ecscr: u32,
    /// When PLLON was set, while it is.
    pll_since: Option<Time>,
    /// tLOCK, the PLL's lock time, if the chip has a PLL.
    pll_lock: Option<Time>,
    /// When the HSI is ready, while HSION is set.
    hsi_ready_at: Option<Time>,
    /// The HSE, once HSEON was set, with the crystal or the clock found then.
    hse: Option<Oscillator>,
    /// The clock on its pin, if it was switched on with HSEBYP set.
    bypass: Option<Bypass>,
    /// The LSE, once LSEON was set, with the crystal found then. RCC puts it
    /// back into what the peripherals share after a system reset.
    lse: Option<Oscillator>,
    /// The clock on its pin, if it was switched on with LSEBYP set.
    lse_bypass: Option<Bypass>,
    /// The LSI's frequency on this chip.
    lsi_hz: u64,
    /// The factory's HSI_TRIM for each of [`HSI`].
    trims: [Option<u32>; 6],
    /// LSI_TRIM at power-on, in its place.
    lsi_trim: u32,
    /// The lowest frequencies that the PLL of this part takes to double and to
    /// triple.
    pll_min: [u64; 2],
    /// The LPTIM needs the HSE switched on before the LSE that clocks it.
    lse_needs_hse: bool,
    /// The chip does not support a division of the HSI by HSIDIV.
    hsidiv_fails: bool,
    /// The LSE was switched on while the HSE was off, on a part that
    /// `lse_needs_hse` says it of.
    lse_without_hse: bool,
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
    /// The LPTIM's gate, which it holds while it is enabled.
    lptim: Gate,
    comparators: [Gate; 3],
    /// The bits of [`COMPSEL`] that the chip has.
    compsels: u32,
    /// The CAN controller's gate, which it holds while it takes part, on a chip
    /// with one.
    can: Option<Gate>,
    lcd: Gate,
    /// The LPUART's gate, on a chip with one.
    lpuart: Option<Gate>,
    /// Those of TIM1 and TIM17, if they can run on the PLL.
    timers: [Option<Gate>; 2],
    /// RCC_BDCR but LSERDY.
    bdcr: u32,
    /// The RTC's gate, which it holds while it runs.
    rtc: Gate,
    /// When the RTC was last reset, by BDRST or at power-on, and when its
    /// clock was last enabled.
    rtc_reset_at: Time,
    rtc_enabled_at: Time,
    /// When the LSI started, as RCC last asked for it.
    lsi_since: Option<Time>,
    /// Nothing has accessed RCC since the last reset.
    csr_is_fresh: bool,
    /// RCC_CSR but LSIRDY.
    csr: u32,
    enables: Vec<Enable>,
    resets: PeripheralResets,
    /// The interrupt line.
    irq: u32,
    waker: Option<Waker>,
}

/// Add the PY32F030's RCC.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F030, description, chip, cx);
}

/// Add the PY32F003's RCC.
pub fn f003_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F003, description, chip, cx);
}

/// Add the PY32F002A's RCC.
pub fn f002a_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F002A, description, chip, cx);
}

/// Add the PY32F040's RCC.
pub fn f040_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F040, description, chip, cx);
}

/// Add the PY32F040-E's RCC.
pub fn f040_e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F040_E, description, chip, cx);
}

/// Add the PY32F031's RCC.
pub fn f031_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F031, description, chip, cx);
}

/// Add the PY32F021's RCC.
pub fn f021_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F021, description, chip, cx);
}

/// Add the PY32F032's RCC.
///
/// PY32F032 Reference Manual (Chinese) V0.3 section 8.7.2: version A has the
/// HSI at 8 MHz alone. The parts of version B end in "-B".
pub fn f032_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let mut traits = F032;
    if !chip.name.ends_with("-B") {
        traits.hsi_words[1..].fill(None);
    }
    add_with(traits, description, chip, cx);
}

/// Add the PY32F002B's RCC.
pub fn f002b_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F002B, description, chip, cx);
}

/// Add the PY32F002B-C's RCC.
pub fn f002b_c_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F002B_C, description, chip, cx);
}

/// Add the PY32L020's RCC.
pub fn l020_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(L020, description, chip, cx);
}

fn add_with(
    traits: Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let rcc = Rcc::new(traits, description, chip, cx);
    let input = chip.lse_pins.as_ref().map(|[input, _]| input);
    cx.shared.lse_input = cx.clock_pin(chip, input);
    cx.shared.hsi = rcc.running_hsi(rcc.tree);
    cx.shared.lsc_is_on = rcc.traits.f031;
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, rcc);
}

/// The bits of [`COMPSEL`] that `chip` has.
fn compsels(chip: &Description) -> u32 {
    let third = if chip.peripheral("COMP3").is_some() { COMPSEL[2] } else { 0 };
    COMPSEL[0] | COMPSEL[1] | third
}

/// The registers with the clock enables of `chip`.
fn enables(chip: &Description, cx: &mut Context) -> Vec<Enable> {
    let mut enables: Vec<Enable> = vec![];
    for gate in &chip.gates {
        let bit = (1 << gate.bit, cx.gate(&gate.peripheral));
        match enables.iter_mut().find(|enable| enable.offset == gate.register) {
            Some(enable) => enable.gates.push(bit),
            None => enables.push(Enable { offset: gate.register, value: 0, gates: vec![bit] }),
        }
    }
    enables
}

/// The gates of the LPUART, and of TIM1 and TIM17 if they can run on the PLL.
/// Each gets a clock domain of its own.
fn selected(
    traits: &Traits,
    chip: &Description,
    cx: &mut Context,
) -> (Option<Gate>, [Option<Gate>; 2]) {
    let lpuart = chip.peripheral("LPUART1").map(|lpuart| cx.gate(&lpuart.name));
    let timers = pll_timers::TIMERS.map(|name| traits.f032.then(|| cx.gate(name)));
    cx.shared.selected.extend(timers.into_iter().flatten().chain(lpuart));
    (lpuart, timers)
}

/// The peripheral reset registers.
fn peripheral_resets(traits: &Traits, chip: &Description) -> PeripheralResets {
    let mut resets = PeripheralResets::new(chip);
    if traits.resets_flash {
        // The code runs on from the flash meanwhile, as the Rust crate py32-hal
        // has it.
        let flash = chip.peripheral("FLASH").expect("a PY32 has a flash");
        resets.add(AHBRSTR, FLASHRST, flash.base);
    }
    resets
}

/// The PLL's lowest input in Hz, to double and to triple.
///
/// Datasheet V1.8 table 5-17: 24 MHz for the x7 version and the parts
/// marked "-E", 16 MHz for the other x6. PY32F040 Datasheet V1.1 table
/// 5-18 has 22.12 MHz to triple. So does PY32F072 Datasheet V1.3 table
/// 5-17, but section 8.1.5 of the PY32F07X Reference Manual V0.2 has the
/// HSI at 16 MHz tripled for the USB device. PY32F031 Datasheet V1.1 table
/// 5-19 has 22 MHz to triple.
fn pll_min(traits: &Traits, chip: &Description) -> [u64; 2] {
    match chip.name.as_str() {
        name if name.starts_with("PY32F07") => [16_000_000; 2],
        // PY32F032 Datasheet V0.11 table 5-20 has one range for any factor.
        _ if traits.f032 => [8_000_000; 2],
        _ if traits.f031 => [16_000_000, 22_000_000],
        _ if traits.f040 => [16_000_000, 22_120_000],
        name if name.ends_with('7') || name.ends_with("-E") => [24_000_000; 2],
        _ => [16_000_000; 2],
    }
}

impl Rcc {
    /// RCC as after power-on.
    fn new(
        traits: Traits,
        description: &PeripheralDescription,
        chip: &Description,
        cx: &mut Context,
    ) -> Rcc {
        let &[irq] = description.interrupts.as_slice() else { panic!("RCC has one interrupt") };
        let enables = enables(chip, cx);
        let word = |at: u32| cx.factory.iter().find(|each| each.0 == at).map(|each| each.1);
        let trims = traits.hsi_words.map(|address| Some(word(address?)? & traits.icscr.hsi_trim));
        let lsi_trim = traits.icscr.lsi_trim_of(traits.lsi_word.and_then(word));
        let timer_clocks = outputs::timer_clocks(&traits, cx);
        let (lpuart, timers) = selected(&traits, chip, cx);
        let lptim = if traits.f032 { "LPTIM1" } else { "LPTIM" };
        // AN1065 V1.6 sections 16 and 7.
        let is_e = chip.name.ends_with("-E");
        let lse_needs_hse = traits.an1065 && !is_e;
        let hsidiv_fails = traits.f040 && !traits.f031 || traits.an1065 && is_e;
        let (ecscr, pll_lock) = (traits.ecscr.1, traits.pll.then(|| cx.time("tLOCK")));
        let adc_divider = (traits.f040 && !traits.f031).then(|| {
            ADC_DIVIDER.map(|signal| {
                let net = cx.signal(signal);
                // Nothing outside the chip loads the net.
                cx.sim.driver_add(net, Electrical::PLACEHOLDER)
            })
        });
        let (pll_min, resets) = (pll_min(&traits, chip), peripheral_resets(&traits, chip));
        let mut rcc = Rcc {
            traits,
            hsi: cx.hsi,
            base: description.base,
            names: Names::new(description),
            tree: Tree { cr: HSION, icscr: 0, cfgr: 0, sws: HSISYS },
            sysclk_changes: 0,
            // RCC's other waits are 0 to 2, and those for the CTC from 6 on.
            mco: Output::new(mco::MCO, 3, mco::Traits::UNMEASURED, cx),
            timer_clocks,
            adc_divider,
            calibration: Calibration::new(chip, cx),
            failure: syscfg::Output::new(css::FAILURE, cx),
            sw: HSISYS,
            pllcfgr: 0,
            ecscr,
            pll_since: None,
            pll_lock,
            hsi_ready_at: Some(Time::ZERO),
            hse: None,
            bypass: None,
            lse: None,
            lse_bypass: None,
            lsi_hz: cx.shared.lsi.hz(),
            trims,
            lsi_trim,
            pll_min,
            lse_needs_hse,
            hsidiv_fails,
            lse_without_hse: false,
            cier: 0,
            cifr: 0,
            enabled_at: [Time::ZERO; 6],
            flagged: [None; 6],
            flag_wait: None,
            ccipr: 0,
            lptim: cx.gate(lptim),
            comparators: ["COMP1", "COMP2", "COMP3"].map(|name| cx.gate(name)),
            compsels: compsels(chip),
            can: chip.peripheral("CAN").map(|can| cx.gate(&can.name)),
            lcd: cx.gate("LCD"),
            lpuart,
            timers,
            bdcr: 0,
            rtc: cx.gate("RTC"),
            rtc_reset_at: Time::ZERO,
            rtc_enabled_at: Time::ZERO,
            lsi_since: None,
            csr_is_fresh: true,
            csr: flag(Reset::PowerOn),
            enables,
            resets,
            irq,
            waker: None,
        };
        rcc.tree.icscr = rcc.icscr_reset();
        rcc.reset_enables();
        let hz = rcc.hclk(rcc.tree).map(|rate| rate.nominal_hz);
        assert_eq!(hz, Ok(chip.reset_hz), "the chip starts at the reset clock");
        rcc
    }

    /// RCC_ICSCR after power-on: the HSI at 8 MHz, or 24 MHz on the PY32F002B
    /// and the PY32F002B-C, with the factory's trim (section 8.6.2).
    fn icscr_reset(&self) -> u32 {
        let index = self.traits.hsi_at_reset;
        let trim = self.trims[index].expect("every chip has a trim for the HSI it starts at");
        let hsi_fs = self.traits.hsi.1[index] << self.traits.icscr.hsi_fs.trailing_zeros();
        self.lsi_trim | hsi_fs | trim
    }

    /// Whether the LPTIM is enabled, with its clock selected as `clock`.
    fn clocks_lptim(&self, clock: u32, cx: &mut BusCx) -> bool {
        self.ccipr & LPTIMSEL == clock && cx.shared::<Shared>().gates.is_held(self.lptim)
    }

    /// Whether an enabled comparator, the voltage detector's filter or the LCD
    /// controller runs from the low-speed clock LSC.
    fn lsc_clocks(&self, cx: &mut BusCx) -> bool {
        if self.ccipr & PVDSEL != 0 && cx.shared::<Shared>().detector_filters {
            return true;
        }
        let gates = &cx.shared::<Shared>().gates;
        gates.is_held(self.lcd)
            || std::iter::zip(COMPSEL, self.comparators)
                .any(|(select, gate)| self.ccipr & select != 0 && gates.is_held(gate))
    }

    fn reset_enables(&mut self) {
        for enable in &mut self.enables {
            enable.value = if enable.offset == AHBENR { SLEEP_ENABLES } else { 0 };
        }
    }

    /// The HSI's rate with RCC_ICSCR at `icscr`.
    ///
    /// The datasheets have it at 8 MHz off by as much, relative to that, as at
    /// its other frequencies, to 0.1 %. The model has one chip's off by the
    /// same at each.
    fn hsi(&self, icscr: u32) -> Result<Rate, PeripheralFault> {
        let index = self.traits.hsi_index(icscr);
        let Some((index, trim)) = index.and_then(|index| Some((index, self.trims[index]?))) else {
            return refused(
                "a frequency of the HSI that this chip does not have (RCC_ICSCR HSI_FS)",
            );
        };
        let fields = &self.traits.icscr;
        if (icscr ^ trim) & fields.hsi_trim & !fields.hsi_steps != 0 {
            return refused("a trim of the HSI's temperature coefficient but the factory's");
        }
        let steps = i64::from(icscr & fields.hsi_steps) - i64::from(trim & fields.hsi_steps);
        let change = steps * self.traits.trim_step;
        if change.abs() > MAX_TRIM {
            return refused("an HSI_TRIM more than 4 % from the factory's for HSI_FS (RCC_ICSCR)");
        }
        let hz = self.traits.hsi.0[index];
        let trimmed =
            |change| self.hsi.rate.derived(hz / 1000 * 1000_u64.strict_add_signed(change));
        let rate = trimmed(change);
        let Some(calibration) = &self.calibration else { return Ok(rate) };
        Ok(Rate { hz: trimmed(change + calibration.change()).hz, ..rate })
    }

    /// The index in the traits' `hsi` of its frequency with the clocks as
    /// `tree`, if it is on.
    fn running_hsi(&self, tree: Tree) -> Option<usize> {
        self.traits.hsi_index(tree.icscr).filter(|_| tree.cr & HSION != 0)
    }

    fn hse_hz(&self) -> u64 {
        self.hse.as_ref().map_or(0, Oscillator::hz)
    }

    fn lse_hz(&self) -> u64 {
        self.lse.as_ref().map_or(0, Oscillator::hz)
    }

    fn pll_source(&self) -> PllSource {
        let two_bits = self.traits.f040 && !self.traits.f031;
        match (two_bits, self.pllcfgr & F040_PLLSRC) {
            (false, 0) | (true, 0b10) => PllSource::Hsi,
            (false, _) | (true, 0b11) => PllSource::Hse,
            _ => PllSource::None,
        }
    }

    /// Whether SYSCLK is the HSI, or the PLL that runs from it.
    fn hsi_clocks_sysclk(&self) -> bool {
        let sws = self.tree.sws;
        sws == HSISYS || sws == PLL && self.pll_source() == PllSource::Hsi
    }

    /// What the PLL multiplies its input by.
    fn pll_factor(&self) -> u64 {
        let pllmul = if self.traits.f032 { F032_PLLMUL } else { PLLMUL };
        if self.traits.f040 { u64::from((self.pllcfgr & pllmul) >> 2) + 2 } else { 2 }
    }

    /// The rate of the PLL's input.
    fn pll_input(&self, icscr: u32) -> Result<Rate, PeripheralFault> {
        match self.pll_source() {
            PllSource::None => refused("the PLL without a clock (RCC_PLLCFGR PLLSRC at 00)"),
            PllSource::Hsi => self.hsi(icscr),
            PllSource::Hse => Ok(self.hse_hz().into()),
        }
    }

    /// Whether the PLL is on and runs from `source`, with RCC_CR at `cr`.
    fn pll_on(&self, source: PllSource, cr: u32) -> bool {
        cr & PLLON != 0 && self.pll_source() == source
    }

    /// Refuse to start the PLL on an input that the part does not take:
    /// Datasheet V1.8 table 5-17, and PY32F040 Datasheet V1.1 table 5-18, which
    /// has a range for each factor. PY32F040 Reference Manual V0.2 section
    /// 8.1.5 gives that chip 12 to 24 MHz.
    // TODO: try 12 MHz on hardware.
    fn pll_input_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let input = self.pll_input(self.tree.icscr)?.nominal_hz;
        let least = self.pll_min[usize::from(self.pll_factor() == 3)];
        if !(least..=24_000_000).contains(&input) {
            return refused("a PLL input that the part does not take by its datasheet");
        }
        if self.traits.f032 && !F032_PLL_HZ.contains(&(input * self.pll_factor())) {
            return refused("a PLL output outside the 48 to 144 MHz of the datasheet");
        }
        if self.traits.an1065 && input != 24_000_000 {
            cx.report(Finding::erratum(cx.time(), "a PLL input other than 24 MHz"));
        }
        Ok(())
    }

    /// SYSCLK's rate as a fraction.
    fn sysclk(&self, tree: Tree) -> Result<(Rate, u64), PeripheralFault> {
        Ok(match tree.sws {
            HSE => (self.hse_hz().into(), 1),
            PLL => {
                let input = self.pll_input(tree.icscr)?;
                let divider = if tree.cr & PLLDIV != 0 { 2 } else { 1 };
                (input.derived(self.pll_factor() * input.nominal_hz), divider)
            }
            LSI => (self.lsi_hz.into(), 1),
            LSE => (self.lse_hz().into(), 1),
            _ => (self.hsi(tree.icscr)?, 1 << ((tree.cr & HSIDIV) >> 11)),
        })
    }

    /// HCLK's rate.
    fn hclk(&self, tree: Tree) -> Result<Rate, PeripheralFault> {
        let (rate, divider) = self.sysclk(tree)?;
        let divider = divider * hpre(tree.cfgr);
        if !rate.nominal_hz.is_multiple_of(divider) {
            return refused("an HCLK frequency that is not a whole number of hertz");
        }
        Ok(rate.derived(rate.nominal_hz / divider))
    }

    /// When the PLL locks, while PLLON is set: tLOCK after it and its input
    /// are on.
    fn pll_ready_at(&self) -> Option<Time> {
        let input = match self.pll_source() {
            PllSource::None => return None,
            PllSource::Hsi => self.hsi_ready_at?,
            PllSource::Hse => self.hse.as_ref()?.ready_at()?,
        };
        Some(self.pll_since?.max(input) + self.pll_lock?)
    }

    /// When the clock of RCC_CIFR's bit `flag` is, or was, ready, while it
    /// runs.
    fn ready_at(&self, flag: u32, shared: &Shared) -> Option<Time> {
        match flag {
            LSIRDYF => shared.lsi.ready_at(),
            LSERDYF => self.lse.as_ref()?.ready_at(),
            HSIRDYF => self.hsi_ready_at,
            HSERDYF => self.hse.as_ref()?.ready_at(),
            PLLRDYF => self.pll_ready_at(),
            _ => None,
        }
    }

    /// `ready` if the clock of `flag` runs and is ready, else 0.
    ///
    /// Section 8.6.1: HSIRDY and HSERDY are cleared "immediately" when their
    /// clock is switched off.
    // TODO: measure on hardware how long PLLRDY, LSERDY and LSIRDY stay set.
    // The model clears them at once too.
    fn ready(&self, flag: u32, ready: u32, cx: &mut BusCx) -> u32 {
        let now = cx.clock.time_of_edge(cx.cycle);
        match self.ready_at(flag, cx.shared::<Shared>()) {
            Some(at) if now >= at => ready,
            _ => 0,
        }
    }

    /// HSERDY if it is set.
    ///
    /// PY32F040 Reference Manual V0.2 section 8.5.1: "When HSEON is cleared,
    /// HSERDY is cleared after 6 HSE clock cycles."
    fn hse_ready(&self, cx: &mut BusCx) -> u32 {
        let now = cx.clock.time_of_edge(cx.cycle);
        match &self.hse {
            Some(hse) if self.traits.f040 && hse.ready(now) => HSERDY,
            _ => self.ready(HSERDYF, HSERDY, cx),
        }
    }

    fn register(&self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            CR => {
                let value = self.tree.cr
                    | self.ready(HSIRDYF, HSIRDY, cx)
                    | self.hse_ready(cx)
                    | self.ready(PLLRDYF, PLLRDY, cx);
                let hidden = if self.traits.hse_is_external { HSEON | HSERDY } else { 0 };
                value & !hidden
            }
            ICSCR => self.tree.icscr,
            CFGR => self.tree.cfgr | self.sw | self.tree.sws << 3,
            PLLCFGR if self.traits.pll => self.pllcfgr,
            ECSCR => self.ecscr,
            CIER => self.cier,
            CIFR => self.cifr,
            // Write-only.
            CICR => 0,
            CCIPR => {
                let compsels = self.ccipr & self.compsels;
                let value = self.ccipr & !self.compsels | compsels << self.traits.compsel_shift;
                if self.traits.f032 {
                    value & !LPTIMSEL | (value & LPTIMSEL) >> F032_LPTIMSEL_SHIFT
                } else {
                    value
                }
            }
            BDCR => self.bdcr | self.ready(LSERDYF, LSERDY, cx),
            CSR => self.csr | self.ready(LSIRDYF, LSIRDY, cx),
            _ => {
                let enable = self.enables.iter().find(|enable| enable.offset == offset);
                let value = enable.map(|enable| enable.value).or(self.resets.read(offset));
                return value.ok_or_else(|| self.names.no_model(offset));
            }
        })
    }

    /// Take a new clock tree, or refuse it and change nothing.
    fn switch(&mut self, tree: Tree, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // With a bypassed oscillator as SYSCLK, HCLK has its edges.
        self.switch_at(tree, self.bypass_edges(tree), cx)
    }

    /// The same, with the edges of the new system clock at `phase` and whole
    /// periods from it, if that is given.
    fn switch_at(
        &mut self,
        tree: Tree,
        phase: Option<Time>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let rate = self.hclk(tree)?;
        self.timers_check(tree, cx)?;
        self.low_power_check(tree, cx)?;
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.ahb_divider_check(shared.hpre, hpre(tree.cfgr))?;
        let changed = rate != shared.clocks.rate();
        let new_edges = changed || tree.sws != self.tree.sws || hpre(tree.cfgr) != shared.hpre;
        let old_divider = shared.clocks.apb_divider();
        shared.clocks.apb_divider_set(ppre(tree.cfgr))?;
        if changed && let Err(fault) = shared.clocks.hclk_set(rate) {
            shared.clocks.apb_divider_set(old_divider).expect("it was allowed a moment ago");
            return Err(fault);
        }
        shared.hpre = hpre(tree.cfgr);
        if ppre(tree.cfgr) != old_divider {
            shared.gates.pclk_changed();
        }
        if tree.sws != self.tree.sws {
            // The system clock runs whatever else asks for it.
            shared.lsi.request(Requester::SysClk, tree.sws == LSI, now);
        }
        match phase {
            Some(phase) if changed || tree.sws != self.tree.sws => {
                cx.clock_switch(cx.cycle + 1, rate, phase);
            }
            None if changed => cx.frequency_set(cx.cycle, rate),
            _ => {}
        }
        if new_edges {
            let edge = phase.unwrap_or_else(|| cx.time());
            gate::sysclk_follow(gate::sysclk(hpre(tree.cfgr), rate.hz, edge), cx);
        }
        cx.shared_mut::<Shared>().hsi = self.running_hsi(tree);
        if self.sysclk(tree) != self.sysclk(self.tree) {
            self.sysclk_changes += 1;
        }
        self.tree = tree;
        for (bit, driver) in self.adc_divider.into_iter().flatten().enumerate() {
            let set = (tree.cr & ADC_DIV) >> ADC_DIV.trailing_zeros() >> bit & 1 != 0;
            cx.drive(driver, if set { Drive::High } else { Drive::Low });
        }
        Ok(())
    }

    /// Tell PWR whether SYSCLK from `tree` is one for the PY32F032's low-power
    /// run mode, and refuse another in it: see
    /// [`crate::pwr`](mod@crate::pwr).
    fn low_power_check(&self, tree: Tree, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.traits.f032 {
            return Ok(());
        }
        let (rate, divider) = self.sysclk(tree)?;
        let is_low = tree.sws == HSISYS && rate.nominal_hz / divider <= 2_000_000;
        let shared = cx.shared_mut::<Shared>();
        if shared.low_power_run && !is_low {
            return refused(
                "another system clock than HSISYS at 2 MHz or below in low-power run mode, or \
                 before PWR_SR's MR_RDY and LPRUN2RUN_RDY are set after it",
            );
        }
        shared.low_power_sysclk = is_low;
        Ok(())
    }

    /// Switch the system clock to the one SW asks for, if it is ready, or
    /// have the chip poll RCC when it will be.
    fn sw_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.sw == self.tree.sws {
            return Ok(());
        }
        let flag = match self.sw {
            HSE => HSERDYF,
            PLL => PLLRDYF,
            LSI => LSIRDYF,
            LSE => LSERDYF,
            _ => HSIRDYF,
        };
        let Some(at) = self.ready_at(flag, cx.shared::<Shared>()) else { return Ok(()) };
        if cx.clock.time_of_edge(cx.cycle) >= at {
            return self.switch(Tree { sws: self.sw, ..self.tree }, cx);
        }
        if let Some(waker) = &self.waker {
            let cycle = cx.clock.edge_at_or_after(at);
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
        Ok(())
    }

    /// Set the flags of the clocks that have become ready since their enable
    /// was set, and have the chip poll RCC when the next will (section 8.6.7).
    fn flags_update(&mut self, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut next: Option<Time> = None;
        for bit in 0..6 {
            let Some(at) = self.ready_at(1 << bit, cx.shared::<Shared>()) else { continue };
            let enabled = self.cier >> bit & 1 != 0 && at >= self.enabled_at[bit];
            if !enabled || self.flagged[bit] == Some(at) {
                continue;
            }
            if at <= now {
                self.cifr |= 1 << bit;
                self.flagged[bit] = Some(at);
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

    /// Go into Stop mode: on HSISYS, with the HSE and the PLL off.
    fn stop(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.traits.stops_on_low_speed && matches!(self.tree.sws, LSI | LSE) {
            return refused("Stop mode with the LSI or the LSE as the system clock");
        }
        if self.tree.cfgr & MCOSEL != 0 {
            return Err(mco::IN_STOP);
        }
        if cx.shared::<Shared>().deep_stop && self.bdcr & LSECSSON != 0 {
            return refused("Deep_stop mode with the LSE's clock security system on");
        }
        if self.hse_clocks_rtc() {
            return refused("Stop mode, which stops the HSE, while the HSE clocks the RTC");
        }
        if self.traits.stops_without_pll && self.tree.cr & PLLON != 0 {
            cx.report(Finding::erratum(cx.time(), "Stop mode with the PLL on (RCC_CR PLLON)"));
        }
        if self.traits.stops_on_hsi && self.tree.sws != HSISYS {
            let by = "Stop mode with the PLL or the HSE as the system clock (RCC_CFGR SWS)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        // The PY32F032 wakes into low-power run mode on the HSISYS it had.
        let kept = if cx.shared::<Shared>().low_power_run { HSIDIV } else { 0 };
        let cr = HSION | self.tree.cr & (ADC_DIV | CSSON | PLLDIV | kept);
        self.switch(Tree { cr, sws: HSISYS, ..self.tree }, cx)?;
        self.sw = HSISYS;
        if let Some(hse) = &mut self.hse {
            hse.request(Requester::Rcc, false, cx.clock.time_of_edge(cx.cycle));
        }
        self.hse_pins_give(false, cx);
        (self.hsi_ready_at, self.pll_since) = (None, None);
        self.flags_update(cx);
        if self.flag_wait.is_some() {
            return refused(
                "Stop mode before a clock is ready whose ready interrupt is enabled (RCC_CIER)",
            );
        }
        Ok(())
    }

    /// Wake from Stop mode, which starts the HSI.
    fn wake(&mut self, cx: &BusCx) {
        self.hsi_ready_at = Some(cx.clock.time_of_edge(cx.cycle) + self.hsi.start_up);
        self.flagged[HSIRDYF.trailing_zeros() as usize] = self.hsi_ready_at;
    }

    /// Take a new RCC_CR, section 8.6.1.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.traits.f032 && value & HSIKERON != 0 {
            return refused("the HSI kept on in Stop mode (RCC_CR HSIKERON)");
        }
        if value & !(CR_BITS | ADC_DIV | PLLDIV) != 0 {
            return refused(RESERVED);
        }
        let (old, sws) = (self.tree.cr, self.tree.sws);
        let external = self.traits.hse_is_external;
        // HSEEN has HSEBYP's place.
        let value = if external && value & HSEBYP != 0 { value | HSEON } else { value };
        // "The HSEBYP bit is set only when the HSE external crystal is
        // disabled." What becomes of another write is not said.
        if !external && old & HSEON != 0 && (value ^ old) & HSEBYP != 0 {
            return refused("a change of RCC_CR's HSEBYP while HSEON is set");
        }
        let mut cr = value & (HSION | HSIDIV | HSEON | HSEBYP | ADC_DIV | PLLDIV | PLLON);
        // "This bit can only be set and cleared by reset."
        cr |= (value | old) & CSSON;
        // HSION stays set while the HSI is used "directly or indirectly as
        // the system clock".
        if self.hsi_clocks_sysclk() {
            cr |= HSION;
        }
        let (starts, stops) = (cr & !old, old & !cr);
        if self.pll_on(PllSource::Hsi, cr) && cr & HSION == 0 {
            return refused("the PLL running from the HSI with HSION clear");
        }
        if stops & PLLON != 0 && sws == PLL {
            return refused("clearing PLLON while the PLL clocks SYSCLK");
        }
        if self.pll_on(PllSource::Hse, cr) && cr & HSEON == 0 {
            return refused("the PLL running from the HSE with HSEON clear");
        }
        if stops & HSEON != 0 && sws == HSE {
            return refused("clearing HSEON while the HSE clocks SYSCLK");
        }
        if stops & HSEON != 0 && self.hse_clocks_rtc() {
            return refused("clearing HSEON while the HSE clocks the RTC");
        }
        if starts & HSEON != 0 {
            let (hse, bypass) = self.hse_find(cr & HSEBYP != 0, cx)?;
            (self.hse, self.bypass) = (Some(hse), bypass);
        }
        if starts & PLLON != 0 {
            self.pll_input_check(cx)?;
        }
        // AN1034E V1.7 section 11: "Division through RCC_CR->HSIDIV is not
        // supported." AN1065 V1.6 section 7 says it of the "-E" parts alone.
        if self.hsidiv_fails && value & !old & HSIDIV != 0 {
            cx.report(Finding::erratum(cx.time(), "a division of the HSI (RCC_CR HSIDIV)"));
        }
        self.switch(Tree { cr, ..self.tree }, cx)?;
        let now = cx.clock.time_of_edge(cx.cycle);
        if (starts | stops) & HSEON != 0
            && let Some(hse) = &mut self.hse
        {
            hse.request(Requester::Rcc, cr & HSEON != 0, now);
            self.hse_pins_give(cr & HSEON != 0, cx);
            self.hse_watch(cx);
        }
        if starts & HSION != 0 {
            self.hsi_ready_at = Some(now + self.hsi.start_up);
        } else if stops & HSION != 0 {
            self.hsi_ready_at = None;
        }
        if starts & PLLON != 0 {
            self.pll_since = Some(now);
        } else if stops & PLLON != 0 {
            self.pll_since = None;
        }
        self.sw_follow(cx)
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

    /// The same for the LSE.
    fn lse_pins_give(&self, to_oscillator: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        match self.lse_bypass {
            Some(_) => shared.lse_input_give(to_oscillator),
            None => shared.lse_pins_give(to_oscillator),
        }
    }

    /// RCC_ECSCR's HSE_STARTUP, which is HSE_RDYSEL on the PY32F032.
    fn hse_startup(&self) -> u32 {
        let field = if self.traits.f032 { HSE_RDYSEL } else { HSE_STARTUP };
        (self.ecscr & field) >> field.trailing_zeros()
    }

    /// The HSE, off, with its crystal, which has to be in the range that
    /// RCC_ECSCR's HSE_FREQ is set for (section 8.6.5), or with the clock on
    /// OSC_IN if it is bypassed.
    // TODO: measure on hardware what HSE_FREQ does to a bypassed HSE. Section
    // 8.6.5 has it select the crystal's range, with 00 for an HSE that is off.
    // The model refuses 00 and takes any clock with the others.
    // TODO: measure on hardware what HSE_STARTUP makes of a crystal's start-up
    // time. The datasheet gives it with 00 alone, so the model refuses others.
    fn hse_find(
        &self,
        bypassed: bool,
        cx: &mut BusCx,
    ) -> Result<(Oscillator, Option<Bypass>), PeripheralFault> {
        let external = self.traits.hse_is_external;
        let hz = match (self.ecscr & HSE_FREQ) >> 2 {
            _ if self.traits.f040 => {
                if !self.traits.f032 && self.ecscr & HSE_DRV == 0 {
                    return refused("the HSE with RCC_ECSCR's HSE_DRV at 00, which is reserved");
                }
                4_000_000..=32_000_000
            }
            0 if external => self.traits.hse_bypass.clone(),
            0 => return refused("the HSE with RCC_ECSCR's HSE_FREQ at 00, which is off"),
            1 => 4_000_000..=8_000_000,
            2 => 8_000_000..=16_000_000,
            _ => 16_000_000..=32_000_000,
        };
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        if bypassed {
            let pin = shared.hse_input.as_ref();
            // Section 9.3.13 asks for an analog port, as below, but "in a user
            // external clock mode, only the pin is reserved for clock input".
            if !external && pin.is_some_and(|pin| !pin.is_analog(&shared.inputs)) {
                return refused("the HSE bypass with its pin not in analog mode (RCC_CR HSEON)");
            }
            let hz = &self.traits.hse_bypass;
            // PY32F040 Reference Manual V0.2 section 8.5.5.
            let pulses = match self.hse_startup() {
                0b00 if self.traits.f040 => 2048,
                0b01 if self.traits.f040 => 1024,
                0b10 if self.traits.f040 => 4096,
                _ => 1,
            };
            let clock = (hz, pulses);
            let (clock, hse, finding) = bypass::find(pin, &shared.inputs, cx.nets, clock, now)?;
            finding.into_iter().for_each(|finding| cx.report(finding));
            return Ok((hse, Some(clock)));
        }
        let pins = shared.hse_pins.as_ref();
        // Section 9.3.13: with HSEON set, the pins' port "needs to be
        // configured as an analog port by software".
        if pins.is_some_and(|pins| !pins.are_analog(&shared.inputs)) {
            return refused("the HSE with one of its pins not in analog mode (RCC_CR HSEON)");
        }
        if self.traits.f040 && self.hse_startup() != 0 {
            return refused(
                "a crystal on the HSE with RCC_ECSCR's HSE_STARTUP or HSE_RDYSEL not at 00",
            );
        }
        let accepts = Accepts {
            hz,
            start_up: self.traits.hse_start_up,
            refused: match self.traits.f040 {
                true => "a crystal outside the HSE's 4 to 32 MHz (RCC_CR HSEON)",
                false => {
                    "a crystal outside the range that RCC_ECSCR's HSE_FREQ selects (RCC_CR HSEON)"
                }
            },
            ..crystal::HSE
        };
        let (hse, findings) = accepts.find(pins, cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok((hse, None))
    }

    /// The LSE, off, with its crystal, or with the clock on OSC32_IN if it is
    /// bypassed. LSE_DRIVER is not 00.
    // TODO: measure on hardware when LSERDY rises with LSEBYP set on the chips
    // before the PY32F040 without LSE_STARTUP, whose manuals do not say. The
    // model takes the first rising edge.
    fn lse_find(
        &self,
        bypassed: bool,
        cx: &mut BusCx,
    ) -> Result<(Oscillator, Option<Bypass>), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if bypassed {
            let pin = shared.lse_input.as_ref();
            // Section 9.3.13, as for the HSE.
            if pin.is_some_and(|pin| !pin.is_analog(&shared.inputs)) {
                return refused("the LSE bypass with its pin not in analog mode (RCC_BDCR LSEON)");
            }
            // PY32F040 Reference Manual V0.2 section 8.5.5, with LSE_STARTUP
            // at 00.
            let pulses = if self.traits.ecscr.0 & LSE_STARTUP != 0 { 2048 } else { 1 };
            let now = cx.clock.time_of_edge(cx.cycle);
            let clock = (&LSE_BYPASS_HZ, pulses);
            let (clock, lse, finding) = bypass::lse_find(pin, &shared.inputs, cx.nets, clock, now)?;
            finding.into_iter().for_each(|finding| cx.report(finding));
            return Ok((lse, Some(clock)));
        }
        let pins = shared.lse_pins.as_ref();
        // Section 9.3.13, as for the HSE.
        if pins.is_some_and(|pins| !pins.are_analog(&shared.inputs)) {
            return refused("the LSE with one of its pins not in analog mode (RCC_BDCR LSEON)");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let driver = (self.ecscr & LSE_DRIVER) >> LSE_DRIVER.trailing_zeros();
        let start_up = self.traits.lse_start_up[driver as usize];
        let (lse, findings) = Accepts { start_up, ..crystal::LSE }.find(pins, cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok((lse, None))
    }

    /// Take a new RCC_ICSCR, section 8.6.2.
    fn icscr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Icscr { hsi_trim, hsi_fs, lsi_trim, lsi_startup, .. } = self.traits.icscr;
        if value & !(hsi_trim | hsi_fs | lsi_trim | lsi_startup) != 0 {
            return refused(RESERVED);
        }
        let changed = value ^ self.tree.icscr;
        if changed & (lsi_trim | lsi_startup) != 0 {
            return refused("a change of the LSI's trim or start-up time (RCC_ICSCR)");
        }
        if changed & hsi_fs != 0 && self.pll_on(PllSource::Hsi, self.tree.cr) {
            return refused("a change of HSI_FS while the PLL runs from the HSI (RCC_ICSCR)");
        }
        // Refused even while the HSI is not the system clock.
        self.hsi(value)?;
        self.switch(Tree { icscr: value, ..self.tree }, cx)
    }

    /// Take a new RCC_CFGR, section 8.6.3.
    fn cfgr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(SW | SWS | HPRE | PPRE | MCO) != 0 {
            return refused(RESERVED);
        }
        // AN1034E V1.7 section 11: HPRE "cannot be switched from 8 to 1-7,
        // otherwise the clock will hang". AN1038 V1.6 has the same of the
        // PY32F031.
        let hpre = |cfgr: u32| (cfgr & HPRE) >> 8;
        // PY32F032 Reference Manual (Chinese) V0.3 section 8.7.3.
        if self.traits.f032 && ((1..8).contains(&hpre(value)) || (1..8).contains(&(value >> 28))) {
            return refused("a reserved value of RCC_CFGR's HPRE or MCOPRE");
        }
        if self.traits.f040 && hpre(self.tree.cfgr) == 8 && (1..8).contains(&hpre(value)) {
            return refused("a change of RCC_CFGR's HPRE from 8 to 1 to 7, which hangs the clock");
        }
        self.output(value, cx.shared::<Shared>())?;
        let sw = value & SW;
        if sw > LSE {
            return refused("a reserved SW value in RCC_CFGR");
        }
        let old = (self.sw, self.tree);
        self.switch(Tree { cfgr: value & (HPRE | PPRE | MCO), ..self.tree }, cx)?;
        self.sw = sw;
        let result = self.sw_follow(cx);
        if result.is_err() {
            self.sw = old.0;
            self.switch(old.1, cx).expect("it was allowed before");
        }
        result
    }

    /// Take a new RCC_ECSCR, section 8.6.5.
    fn ecscr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !self.traits.ecscr.0 != 0 {
            return refused(RESERVED);
        }
        if value & LSE_STARTUP != 0 {
            return refused("a change of the LSE's stabilisation time (RCC_ECSCR LSE_STARTUP)");
        }
        // HSE_FREQ, or the fields that the PY32F040 has there.
        if (value ^ self.ecscr) & 0x1F != 0 && self.tree.cr & HSEON != 0 {
            return refused("a change of the HSE's setup in RCC_ECSCR while HSEON is set");
        }
        if self.traits.f032 && value ^ self.ecscr != 0 && self.bdcr & LSEON != 0 {
            let changed = (value ^ self.ecscr) & LSE_DRIVER;
            if changed != 0 {
                return refused("a change of RCC_ECSCR's LSE_DRIVER while LSEON is set");
            }
        } else if !self.traits.f032 && value & LSE_DRIVER == 0 && self.bdcr & LSEON != 0 {
            return refused(
                "RCC_ECSCR's LSE_DRIVER at 00, which is off or reserved, while LSEON is set",
            );
        }
        self.ecscr = value;
        Ok(())
    }

    /// Refuse the reserved bits of RCC_BDCR, and what the model does not have.
    /// Returns the bits of RTC_HSEDIV_SEL, if there are any.
    fn bdcr_check(&self, value: u32) -> Result<u32, PeripheralFault> {
        let hsediv = if self.traits.f032 { RTC_HSEDIV } else { 0 };
        if self.traits.f032 && value & IWDGSEL != 0 {
            return refused("the LSE as the clock of the IWDG (RCC_BDCR IWDGSEL)");
        }
        if self.traits.f032 && value & RTCSEL == RTCSEL_HSE && value & RTC_HSEDIV != RTC_HSEDIV_128
        {
            return refused("the HSE divided by 8 or 32 for the RTC (RCC_BDCR RTC_HSEDIV_SEL)");
        }
        if value & !(BDCR_BITS | hsediv) != 0 {
            return refused(RESERVED);
        }
        Ok(hsediv)
    }

    /// Refuse a change of the low-speed clock LSC to that of the RCC_BDCR
    /// `value` that the model does not have.
    fn lsc_check(&self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & LSCOEN != 0 && !self.traits.f040 {
            return refused("the output of the low-speed clock LSC (RCC_BDCR LSCOEN)");
        }
        if (value ^ self.bdcr) & LSCOSEL != 0 && self.lsc_clocks(cx) {
            return refused(
                "a change of RCC_BDCR's LSCOSEL while the LSC clocks a comparator, the voltage \
                 detector or the LCD controller",
            );
        }
        if self.bdcr & !value & LSCOEN != 0 && cx.shared::<Shared>().gates.is_held(self.lcd) {
            return refused("clearing RCC_BDCR's LSCOEN while the LSC clocks the LCD controller");
        }
        Ok(())
    }

    /// Take a new RCC_BDCR, section 8.6.18, which ignores writes unless
    /// PWR_CR1's DBP is set, if there is one.
    fn bdcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.traits.bdcr_needs_dbp && !cx.shared::<Shared>().dbp {
            return Ok(());
        }
        let hsediv = self.bdcr_check(value)?;
        let value = self.lse_security(value, cx)?;
        if (value ^ self.bdcr) & LSEBYP != 0 && self.bdcr & LSEON != 0 {
            return refused("a change of RCC_BDCR's LSEBYP while LSEON is set");
        }
        self.lsc_check(value, cx)?;
        if value & BDRST != 0 && (value | self.bdcr) & LSEON != 0 {
            return refused("a reset of the RTC domain while the LSE runs (RCC_BDCR BDRST)");
        }
        // Section 8.6.18, RTCSEL: "BDRST soft reset to 00".
        let value = if value & BDRST != 0 { value & !(RTCSEL | RTCEN | hsediv) } else { value };
        let changed = value ^ self.bdcr;
        if value & BDRST == 0 {
            self.rtc_clock_check(value, cx)?;
        }
        if changed & LSEON != 0 {
            if self.tree.sws == LSE {
                return refused("clearing LSEON while the LSE clocks SYSCLK");
            }
            if self.clocks_lptim(LPTIM_LSE, cx) {
                return refused("clearing LSEON while the LSE clocks the LPTIM");
            }
            if self.clocks_lpuart(lpuart::LSE, cx) {
                return refused("clearing LSEON while the LSE clocks the LPUART");
            }
            if self.bdcr & LSCOSEL != 0 && self.lsc_clocks(cx) {
                return refused(
                    "clearing LSEON while the LSE clocks a comparator, the voltage detector or \
                     the LCD controller",
                );
            }
            if !self.traits.f032 && self.ecscr & LSE_DRIVER == 0 {
                return refused(
                    "the LSE with RCC_ECSCR's LSE_DRIVER at 00, which is off or reserved",
                );
            }
            if value & LSEON != 0 {
                let (lse, bypass) = self.lse_find(value & LSEBYP != 0, cx)?;
                (self.lse, self.lse_bypass) = (Some(lse), bypass);
            }
            if let Some(lse) = &mut self.lse {
                lse.request(Requester::Rcc, value & LSEON != 0, cx.clock.time_of_edge(cx.cycle));
            }
            self.lse_without_hse =
                self.lse_needs_hse && value & LSEON != 0 && self.tree.cr & HSEON == 0;
            let shared = cx.shared_mut::<Shared>();
            shared.lse.clone_from(&self.lse);
            shared.lse_without_hse = self.lse_without_hse;
            self.lse_pins_give(value & LSEON != 0, cx);
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if changed & value & BDRST != 0 {
            self.rtc_reset_at = now;
            cx.shared_mut::<Shared>().gates.hold(self.rtc, false);
        }
        if changed & value & RTCEN != 0 {
            self.rtc_enabled_at = now;
        }
        if changed & LSECSSON != 0 {
            if value & LSECSSON != 0 && self.traits.sets_lsion {
                self.csr |= LSION;
            }
            self.lsi_request(value, now, cx);
        }
        self.bdcr = value & !LSERDY;
        let shared = cx.shared_mut::<Shared>();
        shared.lsc_is_lse = value & LSCOSEL != 0;
        shared.lsc_is_on = value & LSCOEN != 0 || self.traits.f031;
        self.rtc_publish(cx);
        self.sw_follow(cx)
    }

    /// The clock that RTCSEL and RTCEN in `bdcr` give the RTC, if any.
    fn rtc_clock(bdcr: u32) -> Option<RtcClock> {
        match bdcr & (RTCEN | RTCSEL) {
            clock if clock == RTCEN | RTCSEL_LSI => Some(RtcClock::Lsi),
            clock if clock == RTCEN | RTCSEL_LSE => Some(RtcClock::Lse),
            clock if clock == RTCEN | RTCSEL_HSE => Some(RtcClock::Hse),
            _ => None,
        }
    }

    fn hse_clocks_rtc(&self) -> bool {
        Rcc::rtc_clock(self.bdcr) == Some(RtcClock::Hse)
    }

    /// Refuse an RTC clock in RCC_BDCR `value` that the manual rules out, or
    /// that would stop or start the RTC in a way the model cannot follow.
    fn rtc_clock_check(&self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let selected = self.bdcr & RTCSEL;
        if selected != 0 && value & RTCSEL != selected {
            // Section 8.6.18: "Once the RTC clock source is selected, it
            // cannot be changed".
            return refused("a change of RCC_BDCR's RTCSEL once set, but by BDRST");
        }
        let (old, new) = (Rcc::rtc_clock(self.bdcr), Rcc::rtc_clock(value));
        if old.is_some() && new.is_none() {
            return refused("clearing RTCEN while the RTC counts (RCC_BDCR)");
        }
        let runs = match new {
            None => true,
            Some(RtcClock::Lse) => value & LSEON != 0,
            Some(RtcClock::Lsi) => cx.shared::<Shared>().lsi.started().is_some(),
            Some(RtcClock::Hse) => self.tree.cr & HSEON != 0,
        };
        if !runs {
            return refused("the RTC's clock while its oscillator is off (RCC_BDCR RTCEN)");
        }
        Ok(())
    }

    /// The RTC domain as RCC_BDCR sets it.
    fn rtc_domain(&self) -> RtcDomain {
        RtcDomain {
            source: Rcc::rtc_clock(self.bdcr),
            enabled: self.bdcr & RTCEN != 0,
            enabled_at: self.rtc_enabled_at,
            held: self.bdcr & BDRST != 0,
            reset_at: self.rtc_reset_at,
        }
    }

    /// Whether RCC_CSR's LSION has the LSI run or, on a chip whose hardware
    /// does not set that, LSECSSON in RCC_BDCR `bdcr`.
    fn lsi_wanted(&self, bdcr: u32) -> bool {
        self.csr & LSION != 0 || !self.traits.sets_lsion && bdcr & LSECSSON != 0
    }

    fn lsi_request(&mut self, bdcr: u32, now: Time, cx: &mut BusCx) {
        let lsi = &mut cx.shared_mut::<Shared>().lsi;
        lsi.request(Requester::Rcc, self.lsi_wanted(bdcr), now);
        self.lsi_since = lsi.started();
    }

    /// Have the LSI run on through a system reset for what that leaves alone.
    fn lsi_resume(&mut self, cx: &mut BusCx) {
        let started = self.lsi_since.unwrap_or_else(|| cx.clock.time_of_edge(cx.cycle));
        let lsi = &mut cx.shared_mut::<Shared>().lsi;
        if self.lsi_wanted(self.bdcr) {
            lsi.resume(Requester::Rcc, started);
        }
        if Rcc::rtc_clock(self.bdcr) == Some(RtcClock::Lsi) {
            lsi.resume(Requester::Rtc, started);
        }
        self.lsi_since = lsi.started();
    }

    /// Set LSION for a hardware watchdog, at the first access after a reset, as
    /// the options may be loaded after RCC is reset.
    ///
    /// The watchdog itself has the LSI run, whatever firmware does to the bit.
    fn lsion_follow(&mut self, cx: &mut BusCx) {
        let fresh = std::mem::take(&mut self.csr_is_fresh);
        if fresh && self.traits.sets_lsion && cx.shared::<Shared>().loaded.hardware_watchdog {
            self.csr |= LSION;
            let now = cx.clock.time_of_edge(cx.cycle);
            self.lsi_request(self.bdcr, now, cx);
        }
    }

    /// Tell the RTC its clock, and ask for the LSI while it is that.
    fn rtc_publish(&mut self, cx: &mut BusCx) {
        let domain = self.rtc_domain();
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        let wanted = domain.source == Some(RtcClock::Lsi);
        shared.lsi.request(Requester::Rtc, wanted, now);
        self.lsi_since = shared.lsi.started();
        shared.hse = self.hse.clone().filter(|_| domain.source == Some(RtcClock::Hse));
        shared.rtc = domain;
    }

    /// Write the bits `mask` covers of RCC_CSR, section 8.6.19.
    fn csr_write(&mut self, mask: u32, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(RESET_FLAGS | RMVF | NRST_FLTDIS | LSIRDY | LSION) != 0 {
            return refused(RESERVED);
        }
        if value & NRST_FLTDIS != 0 {
            return refused("NRST without its filter (RCC_CSR NRST_FLTDIS)");
        }
        if mask & LSION != 0 {
            if self.csr & !value & LSION != 0 && self.tree.sws == LSI {
                return refused("clearing LSION while the LSI clocks SYSCLK");
            }
            if self.csr & !value & LSION != 0 && self.clocks_lptim(LPTIM_LSI, cx) {
                return refused("clearing LSION while the LSI clocks the LPTIM");
            }
            if self.csr & !value & LSION != 0 && self.clocks_lpuart(lpuart::LSI, cx) {
                return refused("clearing LSION while the LSI clocks the LPUART");
            }
            if self.csr & !value & LSION != 0 && self.bdcr & LSCOSEL == 0 && self.lsc_clocks(cx) {
                return refused(
                    "clearing LSION while the LSI clocks a comparator, the voltage detector or \
                     the LCD controller",
                );
            }
            if self.csr & !value & LSION != 0 && Rcc::rtc_clock(self.bdcr) == Some(RtcClock::Lsi) {
                return refused("clearing LSION while the LSI clocks the RTC");
            }
            self.csr = self.csr & !LSION | value & LSION;
            let now = cx.clock.time_of_edge(cx.cycle);
            self.lsi_request(self.bdcr, now, cx);
        }
        if mask & RMVF != 0 {
            // TODO: measure on hardware what RMVF reads after it is set. The
            // manual has it read-write, so the model keeps it.
            self.csr = self.csr & !RMVF | value & RMVF;
            if value & RMVF != 0 {
                self.csr &= !RESET_FLAGS;
            }
        }
        self.sw_follow(cx)
    }

    /// Take a new value of the enable register at `offset`.
    fn write_enable(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(index) = self.enables.iter().position(|enable| enable.offset == offset) else {
            return Err(self.names.no_model(offset));
        };
        let enable = &self.enables[index];
        let fixed = if offset == AHBENR { SLEEP_ENABLES } else { 0 };
        if value & fixed != fixed {
            return refused("stopping the flash or the SRAM in sleep mode (RCC_AHBENR)");
        }
        let divides_timers = self.traits.divides_timers && offset == APBENR1;
        let others = fixed | if divides_timers { TIMDIV_EN } else { 0 };
        let mask = enable.gates.iter().fold(others, |mask, (bit, _)| mask | bit);
        if value & !mask != 0 {
            return refused(RESERVED);
        }
        let gates = enable.gates.iter().map(|&(bit, gate)| (gate, value & bit != 0));
        let gates = gates.collect::<Vec<_>>();
        if divides_timers {
            let multiple = if value & TIMDIV_EN != 0 { 1 } else { 2 };
            let what = "changing RCC_APBENR1 TIMDIV_EN while a peripheral counts PCLK cycles";
            cx.shared_mut::<Shared>().clocks.timer_multiple_set(multiple, what)?;
        }
        self.lpuart_open(&gates, cx)?;
        self.timers_open(&gates, cx)?;
        gate::switch(&gates, cx)?;
        self.enables[index].value = value;
        Ok(())
    }

    /// Take a new value of the reset register at `offset`.
    ///
    /// AN1065 V1.6 section 7 and AN1034E V1.7 section 11: with an APB prescaler
    /// of n above 1, firmware has to add n + 2 NOPs after a peripheral's reset
    /// before it accesses its registers.
    fn resets_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let old = self.resets.read(offset).expect("the caller knows the register");
        self.resets.write(offset, value, cx)?;
        let divider = cx.shared::<Shared>().clocks.apb_divider();
        if self.traits.settles_after_reset && divider > 1 && matches!(offset, APBRSTR1 | APBRSTR2) {
            // A load right after the write is one cycle after it.
            let cycle = cx.cycle + 1 + divider + 2;
            for base in self.resets.behind(offset, old & !value) {
                cx.peripheral_settle(base, cycle, RESET_ACCESS);
            }
        }
        Ok(())
    }

    /// Select the clocks of peripherals: section 8.6.17.
    fn ccipr_write(&mut self, new: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (shift, compsels) = (self.traits.compsel_shift, self.compsels);
        // Puya's HAL reads the bits and writes them back with a copy
        // where the PY32F030 has them, which the manual reserves.
        // TODO: check on hardware whether the manual's alone work.
        let copy = new >> shift & compsels;
        let new = if new & compsels == copy { new & !compsels | copy << shift } else { new };
        let new = if self.traits.f032 {
            if new & F032_CLOCKS != 0 {
                return refused("the PLL or the HSI as the ADC's clock (RCC_CCIPR ADCSEL)");
            }
            if new & LPTIMSEL != 0 || new & LPTIMSEL >> 2 == 0b10 << 16 {
                return refused(RESERVED);
            }
            new & !(LPTIMSEL >> F032_LPTIMSEL_SHIFT) | (new << F032_LPTIMSEL_SHIFT) & LPTIMSEL
        } else {
            new
        };
        let timers = if self.traits.f031 { TIMCLKCTRL } else { 0 };
        let lpuart = if self.lpuart.is_some() { lpuart::LPUART1SEL } else { 0 };
        let timsels = if self.traits.f032 { pll_timers::TIMSELS } else { 0 };
        let others = lpuart | timsels | LPTIMSEL | PVDSEL | timers | self.can.map_or(0, |_| CANSEL);
        if new & !(others | compsels << shift) != 0 {
            return refused(RESERVED);
        }
        let new = new & others | new >> shift & compsels;
        self.lpuart_check(new, cx)?;
        self.timsel_check(new, cx)?;
        if (new ^ self.ccipr) & LPTIMSEL != 0 && cx.shared::<Shared>().gates.is_held(self.lptim) {
            return refused("a change of RCC_CCIPR's LPTIMSEL while the LPTIM is enabled");
        }
        let gates = &cx.shared::<Shared>().gates;
        if std::iter::zip(COMPSEL, self.comparators)
            .any(|(select, gate)| (new ^ self.ccipr) & select != 0 && gates.is_held(gate))
        {
            return refused("a change of a comparator's clock in RCC_CCIPR while it is on");
        }
        if (new ^ self.ccipr) & PVDSEL != 0 && cx.shared::<Shared>().detector_filters {
            return refused("a change of RCC_CCIPR's PVDSEL while the detector's filter is on");
        }
        if let Some(can) = self.can
            && (new ^ self.ccipr) & CANSEL != 0
            && gates.is_held(can)
        {
            return refused("a change of RCC_CCIPR's CANSEL while CAN_MCR's RESET is clear");
        }
        if self.traits.f031 {
            let multiple = if new & TIMCLKCTRL != 0 { 1 } else { 2 };
            let what = "changing RCC_CCIPR TIMCLKCTRL while a peripheral counts PCLK cycles";
            cx.shared_mut::<Shared>().clocks.timer_multiple_set(multiple, what)?;
        }
        self.ccipr = new;
        cx.shared_mut::<Shared>().ccipr = new;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        mask: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        // A narrow write keeps the other bytes as they read.
        let old = self.register(offset, cx)?;
        let new = old & !mask | value;
        self.traits.check(offset, old, new)?;
        match offset {
            CR => self.cr_write(new, cx),
            ICSCR => self.icscr_write(new, cx),
            CFGR => self.cfgr_write(new, cx),
            PLLCFGR if !self.traits.f040 && new & !PLLSRC != 0 => refused(RESERVED),
            // PY32F032 Reference Manual (Chinese) V0.3 section 8.7.4.
            PLLCFGR
                if self.traits.f032
                    && (new & !(F032_PLLMUL | PLLSRC) != 0
                        || new & F032_PLLMUL > 0b1_0000 << 2) =>
            {
                refused("a reserved bit or value in RCC_PLLCFGR")
            }
            PLLCFGR
                if self.traits.f031
                    && !self.traits.f032
                    && (new & !(PLLMUL | PLLSRC) != 0 || new & PLLMUL > 0b01 << 2)
                    || self.traits.f040
                        && !self.traits.f031
                        && (new & !(PLLMUL | F040_PLLSRC) != 0
                            || new & F040_PLLSRC == 0b01
                            || (new & PLLMUL) >> 2 > 0b01) =>
            {
                refused("a reserved bit or value in RCC_PLLCFGR")
            }
            // Section 8.1.5: once the PLL is on, its configuration "cannot be
            // changed".
            PLLCFGR if new != self.pllcfgr && self.tree.cr & PLLON != 0 => {
                refused("a change of RCC_PLLCFGR while PLLON is set")
            }
            PLLCFGR => {
                self.pllcfgr = new;
                Ok(())
            }
            ECSCR => self.ecscr_write(new),
            CIER if new & !READY_FLAGS != 0 => refused(RESERVED),
            CIER => {
                self.flags_update(cx);
                let now = cx.clock.time_of_edge(cx.cycle);
                for bit in (0..6).filter(|bit| (new & !self.cier) >> bit & 1 != 0) {
                    self.enabled_at[bit] = now;
                }
                self.cier = new;
                Ok(())
            }
            // Read-only.
            CIFR => Ok(()),
            CICR if value & !(READY_FLAGS | CSSC | LSECSSC) != 0 => refused(RESERVED),
            CICR => {
                self.flags_update(cx);
                self.cifr &= !value;
                Ok(())
            }
            CCIPR => self.ccipr_write(new, cx),
            BDCR => self.bdcr_write(new, cx),
            CSR => self.csr_write(mask, value, cx),
            IOPRSTR..=APBRSTR2 => self.resets_write(offset, new, cx),
            _ => self.write_enable(offset, new, cx),
        }
    }
}

/// RCC takes words, halfwords and bytes (section 8.6).
impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        self.lsion_follow(cx);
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
        let (mask, shift) = lanes(offset, size);
        self.lsion_follow(cx);
        self.register_write(offset & !3, mask, value << shift & mask, cx)?;
        // The write may have started a clock whose flag RCC waits for, or
        // stopped the one that is put out.
        self.flags_update(cx);
        self.output(self.tree.cfgr, cx.shared::<Shared>()).map(|_| ())
    }
}

/// The system clock switches when the clock SW asks for becomes ready.
impl Peripheral for Rcc {
    fn poll(&mut self, cx: &mut BusCx) {
        let followed = self.hse_check(cx).and_then(|()| self.lse_check(cx));
        let followed = followed.and_then(|()| self.sw_follow(cx));
        let followed = followed.and_then(|()| self.calibration_follow(cx));
        if let Err(fault) = followed.and_then(|()| self.output_follow(cx)) {
            cx.fault(fault);
        }
        self.timer_clocks_follow(cx);
        self.hse_watch(cx);
        self.lse_watch(cx);
        self.flags_update(cx);
        self.failure_signal(cx);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            Some(_) => self.stop(cx)?,
            None => self.wake(cx),
        }
        Ok(())
    }

    /// The clock ready interrupt and the NMI, while a flag is set.
    fn interrupts(&self, _cycle: u64) -> u64 {
        self.requests()
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// The registers go back to their reset values. The clock tree and the
    /// gates are shared, and the chip puts those back itself.
    ///
    /// Only a power reset resets RCC_ICSCR, but on the PY32F040, RCC_BDCR with
    /// the LSE, and the reset flags (sections 8.6.2, 8.6.18 and 8.6.19).
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if matches!(cause, Reset::Standby | Reset::Shutdown) {
            return Err(PeripheralFault::Unmodelled {
                what: "a Standby or Shutdown mode, which the chip does not have",
            });
        }
        if cause == Reset::PowerOn || !self.traits.keeps_icscr {
            self.tree.icscr = self.icscr_reset();
        }
        if cause == Reset::PowerOn {
            self.bdcr = 0;
            self.lse_without_hse = false;
            self.csr = 0;
            self.rtc_reset_at = cx.clock.time_of_edge(cx.cycle);
            self.lsi_since = None;
            (self.lse, self.lse_bypass) = (None, None);
        } else if self.hse_clocks_rtc() {
            return refused("a system reset, which stops the HSE, while the HSE clocks the RTC");
        } else {
            let shared = cx.shared_mut::<Shared>();
            shared.lse.clone_from(&self.lse);
            match self.lse_bypass {
                Some(_) => shared.lse_input_give(self.bdcr & LSEON != 0),
                None => shared.lse_pins_give(self.bdcr & LSEON != 0),
            }
        }
        let shared = cx.shared_mut::<Shared>();
        shared.rtc = self.rtc_domain();
        shared.lsc_is_lse = self.bdcr & LSCOSEL != 0;
        shared.lsc_is_on = self.bdcr & LSCOEN != 0 || self.traits.f031;
        shared.lse_without_hse = self.lse_without_hse;
        let kept = if self.traits.keeps_lsion { RESET_FLAGS | LSION } else { RESET_FLAGS };
        self.csr = self.csr & kept | flag(cause);
        if self.bdcr & LSECSSON != 0 && self.traits.sets_lsion {
            self.csr |= LSION;
        }
        self.csr_is_fresh = true;
        self.lsi_resume(cx);
        self.mco.reset(cx);
        self.timer_clocks.iter_mut().for_each(|clock| clock.reset(cx));
        if let Some(calibration) = &mut self.calibration {
            calibration.reset(cx);
        }
        (self.hse, self.bypass) = (None, None);
        self.tree = Tree { cr: HSION, cfgr: 0, sws: HSISYS, ..self.tree };
        (self.sw, self.pllcfgr, self.ecscr) = (HSISYS, 0, self.traits.ecscr.1);
        (self.pll_since, self.hsi_ready_at) = (None, Some(Time::ZERO));
        (self.cier, self.cifr, self.ccipr) = (0, 0, 0);
        // The chip has forgotten RCC's waits.
        (self.flagged, self.flag_wait) = ([None; 6], None);
        self.reset_enables();
        self.kernels_reset(cx);
        self.resets.reset();
        // The chip's clock is back at that of power-on, and the HSI is where
        // RCC_ICSCR still has it.
        self.switch(self.tree, cx)
    }
}

pub(crate) mod calibration;
pub(crate) mod css;
pub mod l090;
mod lpuart;
pub mod outputs;
mod pll_timers;

#[cfg(test)]
mod bypass_tests;
#[cfg(test)]
mod crystal_tests;
#[cfg(test)]
mod css_tests;
#[cfg(test)]
mod erratum_tests;
#[cfg(test)]
mod lse_tests;
#[cfg(test)]
mod output_tests;
#[cfg(test)]
mod reset_tests;
#[cfg(test)]
mod tests;
