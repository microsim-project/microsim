//! The PY32L090's RCC: PY32L090 Reference Manual (Chinese) V0.2 chapter 6,
//! cited here as RM, PY32T090 Reference Manual V0.3 chapter 6 for what that
//! does not say, and PY32L090 Datasheet V1.4, cited as DS.
//!
//! It is laid out as the PY32F030's (see [`crate::rcc`]), but for the
//! following.
//!
//! - The MSI, at 2 MHz, is a system clock of its own, divided by MSIDIV.
//! - The HSI runs at 8, 16, 22.12, 24, 48 or 64 MHz by HSI_FS, and a system
//!   reset puts it back at 8 MHz (section 6.4.2).
//! - The PLL multiplies by 2 to 18, from 8 to 24 MHz to 48 to 72 MHz (DS table
//!   5-25).
//! - The LSI's switch and trim are in RCC_BDCR with the LSE's drive, and a
//!   system reset leaves them all. Writes of it need PWR_CR1's DBP. BDRST puts
//!   all but the drive, the LSI's trim and LSE_RDYSEL back (section 6.4.18).
//! - The LSE starts as LSEEN is written 0101 and stops with 1010.
//! - HSIRDY stays set for 3 cycles of the HSI after HSION is cleared, and
//!   MSIRDY for 3 of the MSI (section 6.4.1).
//! - An LSE that fails with LSECSSON set leaves the system clock and the RTC to
//!   the LSI (section 6.3.3.2).
//! - TIMCLKCTRL in RCC_CCIPR has the timers run on PCLK where they run on twice
//!   PCLK without it.
//! - LPUART1 and LPUART2 run on PCLK, SYSCLK, the LSI or the LSE, which
//!   RCC_CCIPR selects while the peripheral's clock is off (section 6.4.17).
//!
//! HSE/32 clocks the RTC: section 6.4.18 and Puya's HAL have it so, where
//! figure 6-2 has HSE/128.
//!
//! Section 6.4.16 has SYSCFGEN set after reset, and Puya's SVD not. The model
//! goes by the latter, as on the PY32F031.
//!
//! A Stop mode stops the HSI, the HSE, the MSI and the PLL, and clears their
//! enable bits. The chip wakes with HSION set, on HSISYS, or with MSION set, on
//! the MSI, from a Stop mode of low-power run mode (sections 6.4.1 and 6.4.3).
//! Standby mode leaves RCC_BDCR and the reset flags, and the LSE and the LSI
//! run on: see [`crate::pwr::l090`].
//!
//! A change of the level on PA0 while the PLL is the system clock is a finding,
//! as section 13 of Puya's application note AN1112 V1.1 rules it out.
//!
//! Not modelled, and a fault: MCO of the HSI_10M, HSIKERON, the trim of the
//! LSI, the coarse trim of the HSI, a crystal with another stabilisation time
//! than the 4096 cycles of HSE_RDYSEL and LSE_RDYSEL at 00, IWDGSEL,
//! NRST_FLTDIS, another clock of the ADC than SYSCLK in RCC_CCIPR, reserved
//! values, and an HCLK that is not a whole number of hertz. So is a failure of
//! an LSE that clocks another peripheral than the RTC, though section 6.3.3.2
//! has the LSI take over there too.
// TODO: check on hardware HSE/32 against HSE/128, what RCC_APBENR2 is after
// reset, and how long PLLRDY, LSERDY and LSIRDY stay set (the model: not at
// all).

use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::{Rate, Time};
use microsim_stm32::bypass::{self, Bypass};
use microsim_stm32::crystal::{self, Accepts};
use microsim_stm32::gate::{self, Gate, Kernel};
use microsim_stm32::hsi::Hsi;
use microsim_stm32::mco::{self, Output};
use microsim_stm32::oscillator::{Oscillator, Requester};
use microsim_stm32::peripheral_reset::{APBRSTR2, IOPRSTR, PeripheralResets};
use microsim_stm32::rcc::{RtcClock, RtcDomain, lanes};
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use super::css::FAILURE;
use super::{
    AHBENR, BDCR, BDRST, CCIPR, CFGR, CICR, CIER, CIFR, COMPSEL, CR, CSR, CSSC, CSSON, ECSCR,
    Enable, F032_PLLMUL as PLLMUL, HPRE, HSE, HSEBYP, HSEON, HSERDY, HSERDYF, HSIDIV, HSION,
    HSIRDY, HSIRDYF, HSISYS, ICSCR, LSE, LSE_BYPASS_HZ, LSEBYP, LSECSSC, LSECSSD, LSECSSON, LSERDY,
    LSERDYF, LSI, LSIRDYF, MAX_TRIM, MCO, MCOPRE, MCOSEL, NRST_FLTDIS, PLL, PLLCFGR, PLLON, PLLRDY,
    PLLRDYF, PLLSRC, PPRE, PVDSEL, RESERVED, RESET_FLAGS, RMVF, RTCEN, RTCSEL, RTCSEL_HSE,
    RTCSEL_LSE, RTCSEL_LSI, SLEEP_ENABLES, SW, SWS, TIMCLKCTRL, Tree, enables, flag, hpre, ppre,
    refused,
};
use crate::{Description, syscfg};

// RCC_CR, section 6.4.1.
const MSIDIV: u32 = 0b111;
const HSIKERON: u32 = 1 << 6;
const MSION: u32 = 1 << 7;
const MSIRDY: u32 = 1 << 9;
const CR_BITS: u32 = MSIDIV
    | MSION
    | HSION
    | MSIRDY
    | HSIRDY
    | HSIDIV
    | HSEON
    | HSERDY
    | HSEBYP
    | CSSON
    | PLLON
    | PLLRDY;

// RCC_ICSCR, section 6.4.2.
/// Steps of about 0.1 % each.
const HSI_TRIM_FINE: u32 = 0x1FF;
const HSI_TRIM: u32 = 0x1FFF;
const HSI_FS: u32 = 0b111 << 13;
/// A reserved bit that is 1 in the register's reset value.
const ICSCR_ONE: u32 = 1 << 24;

/// The fastest system clock with PWR_CR1's MR_VSEL at 10, section 5.4.1.
pub(crate) const LOW_VOLTAGE_HZ: u64 = 8_000_000;

/// SWS's value for the MSI, section 6.4.3.
const MSI: u32 = 5;

/// The HSI's frequencies and the HSI_FS of each, which is 1 or 7 for 8 MHz too.
const HSI: [u64; 6] = [8_000_000, 16_000_000, 22_120_000, 24_000_000, 48_000_000, 64_000_000];

/// The factory configuration that RCC uses: the trims of the HSI at each of
/// [`HSI`], and that of the LSI at 32.768 kHz. Sections 6.4.2 and 6.4.18.
///
/// Each chip has its own. No document gives a typical one, so these have the
/// reset values of the trims.
///
/// The documents disagree on where the LSI's is. Section 6.4.18 has the
/// hardware load it from 0x1FFF_1F30, which is what the model does. That
/// section of the PY32T090's Reference Manual V0.3 has 0x1FFF_1F24, from where
/// `SystemInit` of Puya's firmware package 0.5.9 copies it to RCC_BDCR. So both
/// words have it.
// TODO: check on hardware.
pub const FACTORY: [(u32, u32); 8] = [
    (0x1FFF_1E04, 0x1100),
    (0x1FFF_1E08, 0x1100),
    (0x1FFF_1E0C, 0x1100),
    (0x1FFF_1E10, 0x1100),
    (0x1FFF_1E14, 0x1100),
    (0x1FFF_1E18, 0x1100),
    (0x1FFF_1F30, 0x100),
    (0x1FFF_1F24, 0x100),
];

/// fPLL_IN and fPLL_OUT, DS table 5-25.
const PLL_IN: RangeInclusive<u64> = 8_000_000..=24_000_000;
const PLL_OUT: RangeInclusive<u64> = 48_000_000..=72_000_000;

/// fHSE_ext, DS table 5-18.
const HSE_BYPASS_HZ: RangeInclusive<u64> = 1_000_000..=32_000_000;

// RCC_ECSCR, section 6.4.5.
const HSE_DRV: u32 = 0b11;
const HSE_RDYSEL: u32 = 0b11 << 2;
const HSE_FILT_ENB: u32 = 1 << 4;

// RCC_CIER, RCC_CIFR and RCC_CICR, sections 6.4.6 to 6.4.8.
const MSIRDYF: u32 = 1 << 2;
const READY_FLAGS: u32 = 0b11_1111;

// RCC_CCIPR, section 6.4.17.
const LPUART1SEL: u32 = 0b11 << 11;
const LPUART2SEL: u32 = 0b11 << 13;
const LPTIM1SEL: u32 = 0b11 << 16;
const LPTIM2SEL: u32 = 0b11 << 18;
const ADCSEL: u32 = 0b11 << 30;
const CCIPR_BITS: u32 =
    TIMCLKCTRL | PVDSEL | COMPSEL[0] | COMPSEL[1] | LPUART1SEL | LPUART2SEL | LPTIM1SEL | LPTIM2SEL;

// RCC_BDCR, section 6.4.18.
const LSEDRV: u32 = 0b11 << 3;
const LSEEN: u32 = 0b1111 << 10;
const LSEEN_ON: u32 = 0b0101 << 10;
const LSEEN_OFF: u32 = 0b1010 << 10;
const LSCSEL: u32 = 1 << 14;
const LSI_TRIM: u32 = 0x1FF << 17;
const LSION: u32 = 1 << 26;
const LSIRDY: u32 = 1 << 27;
const LSE_RDYSEL: u32 = 0b11 << 28;
const IWDGSEL: u32 = 1 << 30;
const BDCR_BITS: u32 = !(1 << 31 | 1 << 7 | 1 << 0);
/// What BDRST leaves as it is.
const BDCR_KEPT: u32 = LSEDRV | LSI_TRIM | LSE_RDYSEL;

/// RCC_CSR's SPERSTF and LPWRRSTF, section 6.4.19. The model never sets them.
const MORE_FLAGS: u32 = 1 << 22 | 1 << 31;

/// RCC's numbers for its waits: for SW's clock, a flag, MCO and the nets of
/// RTCCLK, HSE/32 and the LSI, then the pins of the HSE's crystal and of the
/// LSE's, and the clocks of their bypasses.
const MCO_WAIT: u64 = 3;
const HSE_WAITS: [u64; 2] = [16, 17];
const LSE_WAITS: [u64; 2] = [18, 19];
const LSE_BYPASS_WAIT: u64 = 20;
const HSE_BYPASS_WAIT: u64 = 2;

/// The registers that have a model, and what they are after a power-on reset.
/// RCC_ICSCR and RCC_BDCR have the trims of the factory.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: CR, reset: Some(HSION) },
    ModelledRegister { name: "ICSCR", offset: ICSCR, reset: Some(ICSCR_ONE | 0x1100) },
    ModelledRegister { name: "CFGR", offset: CFGR, reset: Some(0) },
    ModelledRegister { name: "PLLCFGR", offset: PLLCFGR, reset: Some(0) },
    ModelledRegister { name: "ECSCR", offset: ECSCR, reset: Some(0) },
    ModelledRegister { name: "CIER", offset: CIER, reset: Some(0) },
    ModelledRegister { name: "CIFR", offset: CIFR, reset: Some(0) },
    ModelledRegister { name: "CICR", offset: CICR, reset: Some(0) },
    ModelledRegister { name: "IOPRSTR", offset: 0x24, reset: Some(0) },
    ModelledRegister { name: "AHBRSTR", offset: 0x28, reset: Some(0) },
    ModelledRegister { name: "APBRSTR1", offset: 0x2C, reset: Some(0) },
    ModelledRegister { name: "APBRSTR2", offset: 0x30, reset: None },
    ModelledRegister { name: "IOPENR", offset: 0x34, reset: Some(0) },
    ModelledRegister { name: "AHBENR", offset: AHBENR, reset: Some(SLEEP_ENABLES) },
    ModelledRegister { name: "APBENR1", offset: 0x3C, reset: Some(0) },
    ModelledRegister { name: "APBENR2", offset: 0x40, reset: None },
    ModelledRegister { name: "CCIPR", offset: CCIPR, reset: Some(0) },
    ModelledRegister { name: "BDCR", offset: BDCR, reset: Some(0x100 << 17 | LSEEN_OFF) },
    ModelledRegister { name: "CSR", offset: CSR, reset: None },
];

/// tSU(HSE), typical, with HSE_DRV at 00, 01 and 10, each for two crystals: DS
/// table 5-20. The frequencies between them are on a line, as for the
/// PY32F030, and the others have the time of the nearer one.
const HSE_START_UPS: [fn(u64) -> Time; 4] = [
    |hz| between(hz, (4_000_000, 2_600), (8_000_000, 6_040)),
    |hz| between(hz, (8_000_000, 1_540), (16_000_000, 1_800)),
    |hz| between(hz, (24_000_000, 700), (32_000_000, 400)),
    // The table has nothing for 11.
    |hz| between(hz, (24_000_000, 700), (32_000_000, 400)),
];

/// The time in microseconds at `hz` between two points of `(hz, us)`.
fn between(hz: u64, (low, from): (u64, u64), (high, to): (u64, u64)) -> Time {
    let above = hz.clamp(low, high) - low;
    Time::from_us((from * (high - low - above) + to * above) / (high - low))
}

/// tSU(LSE), typical, by LSEDRV: DS table 5-21.
const LSE_START_UPS: [fn(u64) -> Time; 4] = [
    |_| Time::from_ms(1_300),
    |_| Time::from_ms(600),
    |_| Time::from_ms(900),
    |_| Time::from_ms(500),
];

/// A peripheral whose clock RCC_CCIPR selects.
struct Selected {
    /// Its field in RCC_CCIPR, and what a refusal calls it.
    field: u32,
    gate: Gate,
}

impl Selected {
    /// The value of the field in `ccipr`.
    fn of(&self, ccipr: u32) -> u32 {
        (ccipr & self.field) >> self.field.trailing_zeros()
    }
}

pub struct Rcc {
    base: u32,
    names: Names,
    hsi: Hsi,
    tree: Tree,
    /// RCC_CFGR's SW: the system clock asked for.
    sw: u32,
    /// How often SYSCLK has changed.
    sysclk_changes: u32,
    mco: Output,
    /// The nets of RTCCLK, HSE/32 and the LSI, for TIM16 and TIM17.
    timer_clocks: [Output; 3],
    /// What drives [`FAILURE`].
    failure: syscfg::Output,
    /// High while the PLL is the system clock, for [`pa0`].
    runs_from_pll: syscfg::Output,
    pllcfgr: u32,
    ecscr: u32,
    /// When PLLON was set, while it is.
    pll_since: Option<Time>,
    /// tLOCK.
    pll_lock: Time,
    /// When the HSI is ready, while HSION is set, and until when HSIRDY stays
    /// set after it was cleared.
    hsi_ready_at: Option<Time>,
    hsi_ready_until: Time,
    msi: Oscillator,
    /// The MSI's frequency on this chip.
    msi_rate: Rate,
    /// The HSE and the LSE, once they were switched on, with the crystal or the
    /// clock found then, and that clock, if it was with the bypass.
    hse: Option<Oscillator>,
    hse_bypass: Option<Bypass>,
    lse: Option<Oscillator>,
    lse_bypass: Option<Bypass>,
    /// The LSI's frequency on this chip.
    lsi_hz: u64,
    /// The factory's HSI_TRIM for each of [`HSI`].
    trims: [u32; 6],
    /// RCC_BDCR's LSI_TRIM from the factory, in its place.
    lsi_trim: u32,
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
    lptims: [Selected; 2],
    lpuarts: [Selected; 2],
    comparators: [Gate; 2],
    lcd: Gate,
    /// RCC_BDCR but LSERDY and LSIRDY.
    bdcr: u32,
    /// When the RTC was last reset, by BDRST or at power-on, and when its clock
    /// was last enabled.
    rtc_reset_at: Time,
    rtc_enabled_at: Time,
    /// When the LSI started, as RCC last asked for it.
    lsi_since: Option<Time>,
    /// Nothing has accessed RCC since the last reset.
    is_fresh: bool,
    csr: u32,
    enables: Vec<Enable>,
    resets: PeripheralResets,
    /// The interrupt line.
    irq: u32,
    waker: Option<Waker>,
}

/// Add the PY32L090's RCC.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let rcc = Rcc::new(description, chip, cx);
    let input = chip.lse_pins.as_ref().map(|[input, _]| input);
    cx.shared.lse_input = cx.clock_pin(chip, input);
    cx.shared.hsi = Some(0);
    pa0::add(cx);
    cx.shared.lsc_is_on = true;
    cx.shared.selected.extend(rcc.lpuarts.iter().map(|lpuart| lpuart.gate));
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, rcc);
}

impl Rcc {
    /// RCC as after power-on.
    fn new(description: &PeripheralDescription, chip: &Description, cx: &mut Context) -> Rcc {
        let &[irq] = description.interrupts.as_slice() else { panic!("RCC has one interrupt") };
        let word = |(at, default): (u32, u32)| {
            cx.factory.iter().find(|each| each.0 == at).map_or(default, |each| each.1)
        };
        let trims = std::array::from_fn(|index| word(FACTORY[index]) & HSI_TRIM);
        let lsi_trim = word(FACTORY[6]) << LSI_TRIM.trailing_zeros() & LSI_TRIM;
        let clocks = [(mco::RTCCLK, 4), (mco::HSE_32, 5), (mco::LSI, 6)];
        let timer_clocks =
            clocks.map(|(signal, wait)| Output::new(signal, wait, mco::Traits::UNMEASURED, cx));
        let msi_rate = Rate { hz: cx.frequency("fMSI").as_hz(), nominal_hz: 2_000_000 };
        let selected = |field, name| Selected { field, gate: cx.gate(name) };
        let rcc = Rcc {
            base: description.base,
            names: Names::new(description),
            hsi: cx.hsi,
            tree: Tree { cr: HSION, icscr: ICSCR_ONE | trims[0], cfgr: 0, sws: HSISYS },
            sw: HSISYS,
            sysclk_changes: 0,
            lptims: [selected(LPTIM1SEL, "LPTIM1"), selected(LPTIM2SEL, "LPTIM2")],
            lpuarts: [selected(LPUART1SEL, "LPUART1"), selected(LPUART2SEL, "LPUART2")],
            comparators: ["COMP1", "COMP2"].map(|name| cx.gate(name)),
            lcd: cx.gate("LCD"),
            mco: Output::new(mco::MCO, MCO_WAIT, mco::Traits::UNMEASURED, cx),
            timer_clocks,
            failure: syscfg::Output::new(FAILURE, cx),
            runs_from_pll: syscfg::Output::new(pa0::RUNS_FROM_PLL, cx),
            pllcfgr: 0,
            ecscr: 0,
            pll_since: None,
            pll_lock: cx.time("tLOCK"),
            hsi_ready_at: Some(Time::ZERO),
            hsi_ready_until: Time::ZERO,
            msi: Oscillator::new(msi_rate.hz, cx.time("tStab(MSI)"), 3),
            msi_rate,
            hse: None,
            hse_bypass: None,
            lse: None,
            lse_bypass: None,
            lsi_hz: cx.shared.lsi.hz(),
            trims,
            lsi_trim,
            cier: 0,
            cifr: 0,
            enabled_at: [Time::ZERO; 6],
            flagged: [None; 6],
            flag_wait: None,
            ccipr: 0,
            bdcr: lsi_trim | LSEEN_OFF,
            rtc_reset_at: Time::ZERO,
            rtc_enabled_at: Time::ZERO,
            lsi_since: None,
            is_fresh: true,
            csr: flag(Reset::PowerOn),
            enables: enables_at_reset(enables(chip, cx)),
            resets: PeripheralResets::new(chip),
            irq,
            waker: None,
        };
        let hz = rcc.hclk(rcc.tree).map(|rate| rate.nominal_hz);
        assert_eq!(hz, Ok(chip.reset_hz), "the chip starts at the reset clock");
        rcc
    }

    fn lse_is_on(bdcr: u32) -> bool {
        bdcr & LSEEN == LSEEN_ON
    }

    /// Whether an enabled comparator, the voltage detector's filter or the LCD
    /// controller runs from the low-speed clock LSC.
    fn lsc_clocks(&self, cx: &mut BusCx) -> bool {
        let shared = cx.shared::<Shared>();
        self.ccipr & PVDSEL != 0 && shared.detector_filters
            || shared.gates.is_held(self.lcd)
            || std::iter::zip(COMPSEL, self.comparators)
                .any(|(select, gate)| self.ccipr & select != 0 && shared.gates.is_held(gate))
    }

    /// Refuse to stop the LSI or the LSE, or to change the LSC, while it clocks
    /// a peripheral that RCC_CCIPR has run from it.
    fn low_speed_check(&self, is_lse: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let gates = &cx.shared::<Shared>().gates;
        let lptim = if is_lse { 0b11 } else { 0b01 };
        if self.lptims.iter().any(|each| each.of(self.ccipr) == lptim && gates.is_held(each.gate)) {
            return refused("stopping the LSI or the LSE while it clocks an LPTIM (RCC_BDCR)");
        }
        let lpuart = if is_lse { 0b11 } else { 0b10 };
        if self.lpuarts.iter().any(|each| each.of(self.ccipr) == lpuart && gates.is_on(each.gate)) {
            return refused("stopping the LSI or the LSE while it clocks an LPUART (RCC_BDCR)");
        }
        if (self.bdcr & LSCSEL != 0) == is_lse && self.lsc_clocks(cx) {
            return refused(
                "stopping the LSI or the LSE while it clocks a comparator, the voltage detector \
                 or the LCD controller (RCC_BDCR)",
            );
        }
        if self.tree.sws == if is_lse { LSE } else { LSI } {
            return refused("stopping the LSI or the LSE while it clocks SYSCLK (RCC_BDCR)");
        }
        Ok(())
    }

    /// The index in [`HSI`] of the frequency that RCC_ICSCR at `icscr` selects.
    fn hsi_index(icscr: u32) -> usize {
        match (icscr & HSI_FS) >> HSI_FS.trailing_zeros() {
            0 | 1 | 7 => 0,
            fs => fs as usize - 1,
        }
    }

    /// The HSI's rate with RCC_ICSCR at `icscr`.
    ///
    /// The model has one chip's HSI off by the same, relative to its frequency,
    /// at each.
    fn hsi(&self, icscr: u32) -> Result<Rate, PeripheralFault> {
        let index = Rcc::hsi_index(icscr);
        let trim = self.trims[index];
        if (icscr ^ trim) & HSI_TRIM & !HSI_TRIM_FINE != 0 {
            return refused("a coarse trim of the HSI but the factory's (RCC_ICSCR HSI_TRIMCR)");
        }
        let change = i64::from(icscr & HSI_TRIM_FINE) - i64::from(trim & HSI_TRIM_FINE);
        if change.abs() > MAX_TRIM {
            return refused(
                "an HSI_TRIMCR more than 4 % from the factory's for HSI_FS (RCC_ICSCR)",
            );
        }
        Ok(self.hsi.rate.derived(HSI[index] / 1000 * 1000_u64.strict_add_signed(change)))
    }

    fn hse_hz(&self) -> u64 {
        self.hse.as_ref().map_or(0, Oscillator::hz)
    }

    fn lse_hz(&self) -> u64 {
        self.lse.as_ref().map_or(0, Oscillator::hz)
    }

    fn pll_is_from_hse(&self) -> bool {
        self.pllcfgr & PLLSRC != 0
    }

    /// Whether the PLL is on and runs from the HSE, or from the HSI, with
    /// RCC_CR at `cr`.
    fn pll_on(&self, from_hse: bool, cr: u32) -> bool {
        cr & PLLON != 0 && self.pll_is_from_hse() == from_hse
    }

    /// Whether SYSCLK is the HSI, or the PLL that runs from it.
    fn hsi_clocks_sysclk(&self) -> bool {
        let sws = self.tree.sws;
        sws == HSISYS || sws == PLL && !self.pll_is_from_hse()
    }

    /// The PLL's output, with the HSI as RCC_ICSCR at `icscr` has it.
    fn pll(&self, icscr: u32) -> Result<Rate, PeripheralFault> {
        let input = match self.pll_is_from_hse() {
            true => self.hse_hz().into(),
            false => self.hsi(icscr)?,
        };
        let factor = u64::from((self.pllcfgr & PLLMUL) >> PLLMUL.trailing_zeros()) + 2;
        let output = input.derived(factor * input.nominal_hz);
        if !PLL_IN.contains(&input.nominal_hz) {
            return refused("a PLL input outside the 8 to 24 MHz of the datasheet");
        }
        if !PLL_OUT.contains(&output.nominal_hz) {
            return refused("a PLL output outside the 48 to 72 MHz of the datasheet");
        }
        Ok(output)
    }

    /// SYSCLK's rate as a fraction.
    fn sysclk(&self, tree: Tree) -> Result<(Rate, u64), PeripheralFault> {
        Ok(match tree.sws {
            HSE => (self.hse_hz().into(), 1),
            PLL => (self.pll(tree.icscr)?, 1),
            LSI => (self.lsi_hz.into(), 1),
            LSE => (self.lse_hz().into(), 1),
            MSI => (self.msi_rate, 1 << (tree.cr & MSIDIV)),
            _ => (self.hsi(tree.icscr)?, 1 << ((tree.cr & HSIDIV) >> HSIDIV.trailing_zeros())),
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

    /// When the clock of RCC_CIFR's bit `flag` is, or was, ready, while it
    /// runs. The PLL locks tLOCK after it and its input are on.
    fn ready_at(&self, flag: u32, shared: &Shared) -> Option<Time> {
        match flag {
            LSIRDYF => shared.lsi.ready_at(),
            LSERDYF => self.lse.as_ref()?.ready_at(),
            MSIRDYF => self.msi.ready_at(),
            HSIRDYF => self.hsi_ready_at,
            HSERDYF => self.hse.as_ref()?.ready_at(),
            PLLRDYF => {
                let from = if self.pll_is_from_hse() { HSERDYF } else { HSIRDYF };
                let input = self.ready_at(from, shared)?;
                Some(self.pll_since?.max(input) + self.pll_lock)
            }
            _ => None,
        }
    }

    /// `bit` if the clock of `flag` runs and is ready, else 0.
    fn ready(&self, flag: u32, bit: u32, cx: &mut BusCx) -> u32 {
        let now = cx.clock.time_of_edge(cx.cycle);
        match self.ready_at(flag, cx.shared::<Shared>()) {
            Some(at) if now >= at => bit,
            _ => 0,
        }
    }

    /// RCC_CR's ready flags. Section 6.4.1: HSERDY is cleared 6 cycles of the
    /// HSE after HSEON, and HSIRDY and MSIRDY 3 cycles of their clocks after
    /// HSION and MSION.
    fn cr_flags(&self, cx: &mut BusCx) -> u32 {
        let now = cx.clock.time_of_edge(cx.cycle);
        let hsi = self.ready(HSIRDYF, HSIRDY, cx) != 0 || now < self.hsi_ready_until;
        let hse = self.hse.as_ref().is_some_and(|hse| hse.ready(now));
        let bit = |is_set, bit| if is_set { bit } else { 0 };
        bit(hsi, HSIRDY)
            | bit(hse, HSERDY)
            | bit(self.msi.ready(now), MSIRDY)
            | self.ready(PLLRDYF, PLLRDY, cx)
    }

    fn register(&self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            CR => self.tree.cr | self.cr_flags(cx),
            ICSCR => self.tree.icscr,
            CFGR => self.tree.cfgr | self.sw | self.tree.sws << SWS.trailing_zeros(),
            PLLCFGR => self.pllcfgr,
            ECSCR => self.ecscr,
            CIER => self.cier,
            CIFR => self.cifr,
            // Write-only.
            CICR => 0,
            CCIPR => self.ccipr,
            BDCR => {
                let ready = self.ready(LSERDYF, LSERDY, cx) | self.ready(LSIRDYF, LSIRDY, cx);
                self.bdcr | ready
            }
            CSR => self.csr,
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
        let now = cx.clock.time_of_edge(cx.cycle);
        cx.shared_mut::<Shared>().clocks.settle(now)?;
        self.power_check(tree, cx)?;
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.ahb_divider_check(shared.hpre, hpre(tree.cfgr))?;
        let changed = rate != shared.clocks.rate();
        let new_source = tree.sws != self.tree.sws;
        let new_edges = changed || new_source || hpre(tree.cfgr) != shared.hpre;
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
        if new_source {
            // The system clock runs whatever else asks for it.
            shared.lsi.request(Requester::SysClk, tree.sws == LSI, now);
        }
        shared.hsi = (tree.cr & HSION != 0).then(|| Rcc::hsi_index(tree.icscr));
        match phase {
            Some(phase) if changed || new_source => cx.clock_switch(cx.cycle + 1, rate, phase),
            None if changed => cx.frequency_set(cx.cycle, rate),
            _ => {}
        }
        if new_edges {
            let edge = phase.unwrap_or_else(|| cx.time());
            gate::sysclk_follow(gate::sysclk(hpre(tree.cfgr), rate.hz, edge), cx);
        }
        if self.sysclk(tree) != self.sysclk(self.tree) {
            self.sysclk_changes += 1;
        }
        self.tree = tree;
        Ok(())
    }

    /// Tell PWR whether SYSCLK from `tree` is one for low-power run mode, and
    /// refuse another in it, and one that is too fast for the lower voltage of
    /// the main regulator: see [`crate::pwr::l090`].
    fn power_check(&self, tree: Tree, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (rate, divider) = self.sysclk(tree)?;
        let shared = cx.shared_mut::<Shared>();
        if shared.low_power_run && tree.sws != MSI {
            return refused(
                "another system clock than the MSI in low-power run mode, or before PWR_SR's \
                 MR_RDY and LPRUN_RUN_SWF are set after it",
            );
        }
        if shared.clocks.range() != 1 && rate.nominal_hz / divider > LOW_VOLTAGE_HZ {
            return refused("a system clock above 8 MHz with PWR_CR1's MR_VSEL at 10");
        }
        shared.low_power_sysclk = tree.sws == MSI;
        Ok(())
    }

    /// Go into a Stop mode: on the MSI from low-power run mode, and else on the
    /// HSI, with the other fast clocks off.
    fn stop(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.tree.cfgr & MCOSEL != 0 {
            return Err(mco::IN_STOP);
        }
        if self.hse_clocks_rtc() {
            return refused("Stop mode, which stops the HSE, while the HSE clocks the RTC");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let kept = self.tree.cr & (HSEBYP | CSSON | HSIDIV | MSIDIV);
        let tree = if cx.shared::<Shared>().low_power_run {
            Tree { cr: kept | MSION, ..self.tree }
        } else {
            let cfgr = self.tree.cfgr;
            if self.tree.cr & HSION == 0 || Rcc::hsi_index(self.tree.icscr) != 0 {
                return refused("Stop mode from run mode without the HSI on at 8 MHz");
            }
            if self.tree.cr & HSIDIV != 0 || hpre(cfgr) != 1 || ppre(cfgr) != 1 {
                return refused("Stop mode from run mode with HSIDIV, HPRE or PPRE other than 1");
            }
            Tree { cr: kept | HSION, sws: HSISYS, ..self.tree }
        };
        self.switch(tree, cx)?;
        self.sw = tree.sws;
        if let Some(hse) = &mut self.hse {
            hse.request(Requester::Rcc, false, now);
        }
        self.hse_pins_give(false, cx);
        self.msi.halt();
        (self.hsi_ready_at, self.pll_since) = (None, None);
        self.hsi_ready_until = Time::ZERO;
        self.flags_update(cx);
        if self.flag_wait.is_some() {
            return refused(
                "Stop mode before a clock is ready whose ready interrupt is enabled (RCC_CIER)",
            );
        }
        Ok(())
    }

    /// Wake from a Stop mode, which starts the HSI or the MSI.
    fn wake(&mut self, cx: &BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        if self.tree.sws == MSI {
            self.msi.request(Requester::Rcc, true, now);
            self.flagged[MSIRDYF.trailing_zeros() as usize] = self.msi.ready_at();
        } else {
            self.hsi_ready_at = Some(now + self.hsi.start_up);
            self.flagged[HSIRDYF.trailing_zeros() as usize] = self.hsi_ready_at;
        }
    }

    /// Check that the chip can go into Standby mode, which resets RCC.
    fn standby_check(&self) -> Result<(), PeripheralFault> {
        if self.tree.cr & (HSION | MSION) == 0 {
            return refused("Standby mode with the HSI and the MSI off");
        }
        if self.hse_clocks_rtc() {
            return refused("Standby mode, which stops the HSE, while the HSE clocks the RTC");
        }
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
            MSI => MSIRDYF,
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
    /// was set, and have the chip poll RCC when the next will (section 6.4.7).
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

    /// Take a new RCC_CR, section 6.4.1.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & HSIKERON != 0 {
            return refused("the HSI kept on in Stop mode (RCC_CR HSIKERON)");
        }
        if value & !CR_BITS != 0 {
            return refused(RESERVED);
        }
        let (old, sws) = (self.tree.cr, self.tree.sws);
        // PY32T090 Reference Manual V0.3 section 6.3.1: "The HSEBYP bit can
        // only be set when the HSE external crystal is disabled." What becomes
        // of another write is not said.
        if old & HSEON != 0 && (value ^ old) & HSEBYP != 0 {
            return refused("a change of RCC_CR's HSEBYP while HSEON is set");
        }
        // The flags are read-only, and only a reset clears CSSON.
        let mut cr = value & !(HSIRDY | MSIRDY | HSERDY | PLLRDY) | old & CSSON;
        // The hardware sets HSION while the HSI is the system clock, directly
        // or not.
        if self.hsi_clocks_sysclk() {
            cr |= HSION;
        }
        let (starts, stops) = (cr & !old, old & !cr);
        if self.pll_on(false, cr) && cr & HSION == 0 {
            return refused("the PLL running from the HSI with HSION clear");
        }
        if self.pll_on(true, cr) && cr & HSEON == 0 {
            return refused("the PLL running from the HSE with HSEON clear");
        }
        if stops & PLLON != 0 && sws == PLL
            || stops & HSEON != 0 && sws == HSE
            || stops & MSION != 0 && sws == MSI
        {
            return refused("clearing RCC_CR's PLLON, HSEON or MSION while it clocks SYSCLK");
        }
        if stops & HSEON != 0 && self.hse_clocks_rtc() {
            return refused("clearing HSEON while the HSE clocks the RTC");
        }
        if starts & HSEON != 0 {
            let (hse, bypass) = self.hse_find(cr & HSEBYP != 0, cx)?;
            (self.hse, self.hse_bypass) = (Some(hse), bypass);
        }
        if starts & PLLON != 0 {
            self.pll(self.tree.icscr)?;
        }
        self.switch(Tree { cr, ..self.tree }, cx)?;
        let now = cx.clock.time_of_edge(cx.cycle);
        if (starts | stops) & HSEON != 0
            && let Some(hse) = &mut self.hse
        {
            hse.request(Requester::Rcc, cr & HSEON != 0, now);
            self.hse_pins_give(cr & HSEON != 0, cx);
        }
        if (starts | stops) & MSION != 0 {
            self.msi.request(Requester::Rcc, cr & MSION != 0, now);
        }
        if starts & HSION != 0 {
            self.hsi_ready_at = Some(now + self.hsi.start_up);
        } else if stops & HSION != 0 {
            self.hsi_stop(now);
        }
        if starts & PLLON != 0 {
            self.pll_since = Some(now);
        } else if stops & PLLON != 0 {
            self.pll_since = None;
        }
        self.sw_follow(cx)
    }

    /// The HSI stops, and HSIRDY is cleared 3 of its cycles later.
    fn hsi_stop(&mut self, now: Time) {
        let was_ready = self.hsi_ready_at.take().is_some_and(|at| now >= at);
        if was_ready && let Ok(rate) = self.hsi(self.tree.icscr) {
            self.hsi_ready_until = now + Time::from_ps(3_000_000_000_000 / rate.hz);
        }
    }

    /// Give the HSE its pins, or only the one it has while it is bypassed, or
    /// give them back to the ports.
    fn hse_pins_give(&self, to_oscillator: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        match self.hse_bypass {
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

    /// The HSE, off, with its crystal, or with the clock on OSC_IN if it is
    /// bypassed.
    fn hse_find(
        &self,
        bypassed: bool,
        cx: &mut BusCx,
    ) -> Result<(Oscillator, Option<Bypass>), PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        let rdysel = (self.ecscr & HSE_RDYSEL) >> HSE_RDYSEL.trailing_zeros();
        if bypassed {
            let pin = shared.hse_input.as_ref();
            if pin.is_some_and(|pin| !pin.is_analog(&shared.inputs)) {
                return refused("the HSE bypass with its pin not in analog mode (RCC_CR HSEON)");
            }
            let clock = (&HSE_BYPASS_HZ, bypass_pulses(rdysel));
            let (clock, hse, finding) = bypass::find(pin, &shared.inputs, cx.nets, clock, now)?;
            finding.into_iter().for_each(|finding| cx.report(finding));
            return Ok((hse, Some(clock)));
        }
        let pins = shared.hse_pins.as_ref();
        if pins.is_some_and(|pins| !pins.are_analog(&shared.inputs)) {
            return refused("the HSE with one of its pins not in analog mode (RCC_CR HSEON)");
        }
        if rdysel != 0 {
            return refused("a crystal on the HSE with RCC_ECSCR's HSE_RDYSEL not at 00");
        }
        let accepts = Accepts {
            hz: 4_000_000..=32_000_000,
            start_up: HSE_START_UPS[(self.ecscr & HSE_DRV) as usize],
            refused: "a crystal outside the HSE's 4 to 32 MHz (RCC_CR HSEON)",
            ..crystal::HSE
        };
        let (hse, findings) = accepts.find(pins, cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        // HSERDY is cleared 6 cycles of the HSE after HSEON.
        Ok((hse.with_stop_cycles(6), None))
    }

    /// The LSE, off, with its crystal, or with the clock on OSC32_IN if it is
    /// bypassed, as RCC_BDCR `bdcr` sets it up.
    fn lse_find(
        &self,
        bdcr: u32,
        cx: &mut BusCx,
    ) -> Result<(Oscillator, Option<Bypass>), PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        let rdysel = (bdcr & LSE_RDYSEL) >> LSE_RDYSEL.trailing_zeros();
        if bdcr & LSEBYP != 0 {
            let pin = shared.lse_input.as_ref();
            if pin.is_some_and(|pin| !pin.is_analog(&shared.inputs)) {
                return refused("the LSE bypass with its pin not in analog mode (RCC_BDCR LSEEN)");
            }
            let clock = (&LSE_BYPASS_HZ, bypass_pulses(rdysel));
            let (clock, lse, finding) = bypass::lse_find(pin, &shared.inputs, cx.nets, clock, now)?;
            finding.into_iter().for_each(|finding| cx.report(finding));
            return Ok((lse, Some(clock)));
        }
        let pins = shared.lse_pins.as_ref();
        if pins.is_some_and(|pins| !pins.are_analog(&shared.inputs)) {
            return refused("the LSE with one of its pins not in analog mode (RCC_BDCR LSEEN)");
        }
        if rdysel != 0 {
            return refused("a crystal on the LSE with RCC_BDCR's LSE_RDYSEL not at 00");
        }
        let start_up = LSE_START_UPS[((bdcr & LSEDRV) >> LSEDRV.trailing_zeros()) as usize];
        let (lse, findings) = Accepts { start_up, ..crystal::LSE }.find(pins, cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok((lse, None))
    }

    /// Take a new RCC_ICSCR, section 6.4.2.
    fn icscr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let value = value | ICSCR_ONE;
        if value & !(HSI_TRIM | HSI_FS | ICSCR_ONE) != 0 {
            return refused(RESERVED);
        }
        if (value ^ self.tree.icscr) & HSI_FS != 0 && self.pll_on(false, self.tree.cr) {
            return refused("a change of HSI_FS while the PLL runs from the HSI (RCC_ICSCR)");
        }
        // Refused even while the HSI is not the system clock.
        self.hsi(value)?;
        self.switch(Tree { icscr: value, ..self.tree }, cx)
    }

    /// Take a new RCC_CFGR, section 6.4.3.
    fn cfgr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(SW | SWS | HPRE | PPRE | MCO) != 0 {
            return refused(RESERVED);
        }
        let hpre = (value & HPRE) >> HPRE.trailing_zeros();
        let mcopre = (value & MCOPRE) >> MCOPRE.trailing_zeros();
        if (1..8).contains(&hpre) || (1..8).contains(&mcopre) {
            return refused("a reserved value of RCC_CFGR's HPRE or MCOPRE");
        }
        self.output(value, cx.shared::<Shared>())?;
        let sw = value & SW;
        if sw > MSI {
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

    /// Take a new RCC_PLLCFGR, section 6.4.4. PY32T090 Reference Manual V0.3
    /// section 6.3.4: to change it, "the PLL must first be disabled".
    fn pllcfgr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(PLLMUL | PLLSRC) != 0 || value & PLLMUL > 0b1_0000 << 2 {
            return refused("a reserved bit or value in RCC_PLLCFGR");
        }
        if value != self.pllcfgr && self.tree.cr & PLLON != 0 {
            return refused("a change of RCC_PLLCFGR while PLLON is set");
        }
        self.pllcfgr = value;
        Ok(())
    }

    /// Take a new RCC_ECSCR, section 6.4.5. The model has none of the glitches
    /// that HSE_FILT_ENB is about.
    fn ecscr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(HSE_DRV | HSE_RDYSEL | HSE_FILT_ENB) != 0 {
            return refused(RESERVED);
        }
        if value != self.ecscr && self.tree.cr & HSEON != 0 {
            return refused("a change of RCC_ECSCR while HSEON is set");
        }
        self.ecscr = value;
        Ok(())
    }

    /// RCC_BDCR with `value` written, as the security system of the LSE lets it
    /// be: LSECSSD is read-only, and LSECSSON stays set until a failure or
    /// BDRST.
    fn lse_security(&self, value: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (failed, on) = (self.bdcr & LSECSSD != 0, self.bdcr & LSECSSON != 0);
        if value & LSECSSON != 0 && !on && self.ready(LSERDYF, LSERDY, cx) == 0 {
            return refused("setting RCC_BDCR's LSECSSON before LSERDY");
        }
        let on = value & LSECSSON != 0 || on && !failed && value & BDRST == 0;
        if failed && on && Rcc::lse_is_on(value) {
            return refused(
                "the LSE switched on after a failure, before RCC_BDCR's LSECSSON is cleared",
            );
        }
        let bits = if on { LSECSSON | self.bdcr & LSECSSD } else { 0 };
        Ok(value & !(LSECSSON | LSECSSD) | bits)
    }

    /// Take a new RCC_BDCR, section 6.4.18, which ignores writes unless
    /// PWR_CR1's DBP is set.
    fn bdcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !cx.shared::<Shared>().dbp {
            return Ok(());
        }
        let value = value & !(LSERDY | LSIRDY);
        if value & !BDCR_BITS != 0 {
            return refused(RESERVED);
        }
        if value & IWDGSEL != 0 {
            return refused("the LSE as the clock of the IWDG (RCC_BDCR IWDGSEL)");
        }
        if (value ^ self.bdcr) & LSI_TRIM != 0 {
            return refused("a change of the LSI's trim (RCC_BDCR LSI_TRIMCR)");
        }
        // BDRST puts the others back at their reset values.
        let value = match value & BDRST {
            0 => value,
            _ => value & (BDCR_KEPT | BDRST) | LSEEN_OFF,
        };
        if !matches!(value & LSEEN, LSEEN_ON | LSEEN_OFF) {
            return refused("a value of RCC_BDCR's LSEEN other than 0101 and 1010");
        }
        let value = self.lse_security(value, cx)?;
        let (was_on, is_on) = (Rcc::lse_is_on(self.bdcr), Rcc::lse_is_on(value));
        let changed = value ^ self.bdcr;
        if changed & (LSEBYP | LSE_RDYSEL | LSEDRV) != 0 && was_on && is_on {
            return refused("a change of the LSE's setup in RCC_BDCR while the LSE is on");
        }
        if changed & LSCSEL != 0 && self.lsc_clocks(cx) {
            return refused(
                "a change of RCC_BDCR's LSCSEL while the LSC clocks a comparator, the voltage \
                 detector or the LCD controller",
            );
        }
        if value & BDRST == 0 {
            self.rtc_clock_check(value, cx)?;
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if was_on != is_on {
            self.lse_switch(value, is_on, cx)?;
        }
        if changed & BDRST & value != 0 {
            self.rtc_reset_at = now;
        }
        if changed & RTCEN & value != 0 {
            self.rtc_enabled_at = now;
        }
        self.lsi_switch(value, cx)?;
        self.rtc_publish(cx);
        self.sw_follow(cx)
    }

    /// Switch the LSE on or off, as RCC_BDCR `value` has it.
    fn lse_switch(&mut self, value: u32, on: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if on {
            let (lse, bypass) = self.lse_find(value, cx)?;
            (self.lse, self.lse_bypass) = (Some(lse), bypass);
        } else {
            self.low_speed_check(true, cx)?;
        }
        if let Some(lse) = &mut self.lse {
            lse.request(Requester::Rcc, on, cx.clock.time_of_edge(cx.cycle));
        }
        cx.shared_mut::<Shared>().lse.clone_from(&self.lse);
        self.lse_pins_give(on, cx);
        Ok(())
    }

    /// Take RCC_BDCR `value` with LSION, which LSECSSON sets as it is set.
    fn lsi_switch(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let secured = value & !self.bdcr & LSECSSON != 0;
        let value = if secured { value | LSION } else { value };
        if self.bdcr & !value & LSION != 0 {
            if value & BDRST == 0 && Rcc::rtc_clock(self.bdcr) == Some(RtcClock::Lsi) {
                return refused("clearing LSION while the LSI clocks the RTC");
            }
            self.low_speed_check(false, cx)?;
        }
        self.bdcr = value;
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        shared.lsi.request(Requester::Rcc, value & LSION != 0, now);
        self.lsi_since = shared.lsi.started();
        Ok(())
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
            // Once selected it cannot be changed, but by BDRST or as the LSE
            // has failed.
            return refused("a change of RCC_BDCR's RTCSEL once set, but by BDRST");
        }
        let (old, new) = (Rcc::rtc_clock(self.bdcr), Rcc::rtc_clock(value));
        if old.is_some() && new.is_none() {
            return refused("clearing RTCEN while the RTC counts (RCC_BDCR)");
        }
        let runs = match new {
            None => true,
            Some(RtcClock::Lse) => Rcc::lse_is_on(value),
            Some(RtcClock::Lsi) => {
                value & LSION != 0 || cx.shared::<Shared>().lsi.started().is_some()
            }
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

    /// Tell the RTC its clock, and ask for the LSI while it is that, and tell
    /// the others which clock the LSC is.
    fn rtc_publish(&mut self, cx: &mut BusCx) {
        let domain = self.rtc_domain();
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        shared.lsi.request(Requester::Rtc, domain.source == Some(RtcClock::Lsi), now);
        self.lsi_since = shared.lsi.started();
        shared.hse = self.hse.clone().filter(|_| domain.source == Some(RtcClock::Hse));
        if let Some(hse) = &mut shared.hse {
            hse.divider_set(32);
        }
        shared.rtc = domain;
        shared.lsc_is_lse = self.bdcr & LSCSEL != 0;
    }

    /// Have the LSI run on through a system reset for what that leaves alone.
    fn lsi_resume(&mut self, cx: &mut BusCx) {
        let started = self.lsi_since.unwrap_or_else(|| cx.clock.time_of_edge(cx.cycle));
        let lsi = &mut cx.shared_mut::<Shared>().lsi;
        if self.bdcr & LSION != 0 {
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
        let fresh = std::mem::take(&mut self.is_fresh);
        if fresh && cx.shared::<Shared>().loaded.hardware_watchdog {
            self.bdcr |= LSION;
            let now = cx.clock.time_of_edge(cx.cycle);
            let lsi = &mut cx.shared_mut::<Shared>().lsi;
            lsi.request(Requester::Rcc, true, now);
            self.lsi_since = lsi.started();
        }
    }

    /// Write the bits `mask` covers of RCC_CSR, section 6.4.19.
    fn csr_write(&mut self, mask: u32, value: u32) -> Result<(), PeripheralFault> {
        if value & !(RESET_FLAGS | MORE_FLAGS | RMVF | NRST_FLTDIS) != 0 {
            return refused(RESERVED);
        }
        if value & NRST_FLTDIS != 0 {
            return refused("NRST without its filter (RCC_CSR NRST_FLTDIS)");
        }
        if mask & RMVF != 0 {
            // As on the PY32F030: the manual has RMVF read-write, so the model
            // keeps it.
            self.csr = self.csr & !RMVF | value & RMVF;
            if value & RMVF != 0 {
                self.csr &= !RESET_FLAGS;
            }
        }
        Ok(())
    }

    /// Take a new value of the enable register at `offset`.
    fn enable_write(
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
        let mask = enable.gates.iter().fold(fixed, |mask, (bit, _)| mask | bit);
        if value & !mask != 0 {
            return refused(RESERVED);
        }
        let gates = enable.gates.iter().map(|&(bit, gate)| (gate, value & bit != 0));
        let gates = gates.collect::<Vec<_>>();
        self.lpuarts_open(&gates, cx)?;
        gate::switch(&gates, cx)?;
        self.enables[index].value = value;
        Ok(())
    }

    /// Give each LPUART whose gate is in `gates`, to be opened, the clock that
    /// RCC_CCIPR selects for it.
    fn lpuarts_open(&self, gates: &[(Gate, bool)], cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        for lpuart in &self.lpuarts {
            if !gates.contains(&(lpuart.gate, true)) || shared.gates.is_on(lpuart.gate) {
                continue;
            }
            let oscillator = match lpuart.of(self.ccipr) {
                0b00 | 0b01 => None,
                0b10 => Some(&shared.lsi),
                _ => self.lse.as_ref(),
            };
            let clock = oscillator.and_then(|clock| Some((clock.hz(), clock.ready_at()?)));
            let kernel = match (lpuart.of(self.ccipr), clock) {
                (0b00, _) => Kernel::Pclk,
                (0b01, _) => Kernel::Sysclk,
                (_, Some((hz, phase))) if now >= phase => {
                    Kernel::Own(OscillatorSource::Phased { hz, phase, lead: None })
                }
                _ => {
                    return refused(
                        "setting LPUART1EN or LPUART2EN while the clock that RCC_CCIPR selects is \
                         off or not ready",
                    );
                }
            };
            shared.gates.kernel_set(lpuart.gate, kernel);
        }
        Ok(())
    }

    /// Select the clocks of peripherals: section 6.4.17, which has each
    /// selection change only while the peripheral's clock is off.
    fn ccipr_write(&mut self, new: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if new & ADCSEL != 0 {
            return refused("the PLL or the HSI as the ADC's clock (RCC_CCIPR ADCSEL)");
        }
        let is_reserved = |lptim: &Selected| lptim.of(new) == 0b10;
        if new & !CCIPR_BITS != 0 || self.lptims.iter().any(is_reserved) {
            return refused("a reserved bit or value in RCC_CCIPR");
        }
        let (old, changed) = (self.ccipr, new ^ self.ccipr);
        let shared = cx.shared::<Shared>();
        let gates = &shared.gates;
        if self.lpuarts.iter().any(|each| each.of(changed) != 0 && gates.is_on(each.gate)) {
            return refused("a change of RCC_CCIPR's LPUARTxSEL while the LPUART's clock is on");
        }
        if self.lptims.iter().any(|each| each.of(changed) != 0 && gates.is_held(each.gate)) {
            return refused("a change of RCC_CCIPR's LPTIMxSEL while the LPTIM is enabled");
        }
        if std::iter::zip(COMPSEL, self.comparators)
            .any(|(select, gate)| changed & select != 0 && gates.is_held(gate))
        {
            return refused("a change of a comparator's clock in RCC_CCIPR while it is on");
        }
        if changed & PVDSEL != 0 && shared.detector_filters {
            return refused("a change of RCC_CCIPR's PVDSEL while the detector's filter is on");
        }
        if (old ^ new) & TIMCLKCTRL != 0 {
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
        match offset {
            CR => self.cr_write(new, cx),
            ICSCR => self.icscr_write(new, cx),
            CFGR => self.cfgr_write(new, cx),
            PLLCFGR => self.pllcfgr_write(new),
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
            CSR => self.csr_write(mask, value),
            IOPRSTR..=APBRSTR2 => self.resets.write(offset, new, cx),
            _ => self.enable_write(offset, new, cx),
        }
    }
}

/// How many pulses of a bypassed clock its ready flag waits for, by HSE_RDYSEL
/// or LSE_RDYSEL: sections 6.4.5 and 6.4.18.
fn bypass_pulses(rdysel: u32) -> u64 {
    match rdysel {
        0b00 => 2048,
        0b01 => 1024,
        0b10 => 4096,
        _ => 1,
    }
}

/// The clock enable registers after a reset.
fn enables_at_reset(mut enables: Vec<Enable>) -> Vec<Enable> {
    for enable in &mut enables {
        enable.value = if enable.offset == AHBENR { SLEEP_ENABLES } else { 0 };
    }
    enables
}

/// RCC takes words, halfwords and bytes (section 6.4).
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
        if let Err(fault) = followed.and_then(|()| self.output_follow(cx)) {
            cx.fault(fault);
        }
        self.timer_clocks_follow(cx);
        self.oscillators_watch(cx);
        self.flags_update(cx);
        self.failure_signal(cx);
        self.pll_signal(cx);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            Some(_) if cx.shared::<Shared>().standby.is_some() => self.standby_check(),
            Some(_) => self.stop(cx),
            None => {
                self.wake(cx);
                Ok(())
            }
        }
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
    /// Only a power-on resets RCC_BDCR, with the LSE and the LSI, and the reset
    /// flags (sections 6.4.18 and 6.4.19).
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        if cause == Reset::PowerOn {
            self.bdcr = self.lsi_trim | LSEEN_OFF;
            self.csr = 0;
            self.rtc_reset_at = now;
            self.lsi_since = None;
            (self.lse, self.lse_bypass) = (None, None);
        } else if self.hse_clocks_rtc() {
            return refused("a system reset, which stops the HSE, while the HSE clocks the RTC");
        } else {
            cx.shared_mut::<Shared>().lse.clone_from(&self.lse);
            self.lse_pins_give(Rcc::lse_is_on(self.bdcr), cx);
        }
        let shared = cx.shared_mut::<Shared>();
        shared.rtc = self.rtc_domain();
        shared.lsc_is_lse = self.bdcr & LSCSEL != 0;
        shared.lsc_is_on = true;
        self.csr = self.csr & RESET_FLAGS | flag(cause);
        self.is_fresh = true;
        self.lsi_resume(cx);
        self.mco.reset(cx);
        self.timer_clocks.iter_mut().for_each(|clock| clock.reset(cx));
        (self.hse, self.hse_bypass) = (None, None);
        self.msi.halt();
        let icscr = ICSCR_ONE | self.trims[0];
        self.tree = Tree { cr: HSION, icscr, cfgr: 0, sws: HSISYS };
        (self.sw, self.pllcfgr, self.ecscr) = (HSISYS, 0, 0);
        (self.pll_since, self.hsi_ready_at) = (None, Some(Time::ZERO));
        self.hsi_ready_until = Time::ZERO;
        (self.cier, self.cifr, self.ccipr) = (0, 0, 0);
        // The chip has forgotten RCC's waits.
        (self.flagged, self.flag_wait) = ([None; 6], None);
        self.enables = enables_at_reset(std::mem::take(&mut self.enables));
        self.kernels_reset(cx);
        self.resets.reset();
        // The chip's clock is back at that of power-on.
        self.switch(self.tree, cx)
    }
}

mod failures;
mod outputs;
mod pa0;

#[cfg(test)]
mod tests;
