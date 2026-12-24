//! Reset and clock control on the STM32F3: RM0316 rev 10 chapter 9, as on the
//! STM32F303xD/E, with the limits of DocID026415 rev 5, its datasheet.
//!
//! The system clock after reset is the 8 MHz HSI (section 9.2.6). RCC_CFGR's SW
//! asks for the HSI, the HSE or the PLL, and SWS shows the one in use, which
//! follows SW once the clock asked for is ready. HCLK is SYSCLK divided by the
//! AHB prescaler, PCLK1 and PCLK2 are HCLK divided by the APB1 and APB2
//! prescalers (section 9.4.2). PCLK1 may not exceed 36 MHz (section 9.2), and
//! HCLK may not go below 100 kHz (ES0261 rev 5 section 2.1.2): see
//! [`crate::clocks`].
//!
//! The PLL multiplies its input by PLLMUL, from 2 to 16. PLLSRC selects the
//! input: the HSI divided by 2, or the HSI or the HSE divided by PREDIV
//! (RCC_CFGR2, whose bit 0 is RCC_CFGR's PLLXTPRE). Section 9.4.2 has PLLSRC
//! 00 as "HSI/2 used as PREDIV1 entry and PREDIV1 forced to div by 2", which
//! could be read as HSI/4. Figure 14 has no divider of the HSI but PREDIV.
//! The model takes 00 as the HSI through PREDIV forced to 2, 4 MHz, as ST's
//! HAL does and as a revision Y STM32F303RET6 runs: PLLMUL x4 gives 16 MHz.
//! The configuration may change only while PLLON is clear (section 9.2.3). As
//! PLLON is set, the input has to be 1 to 24 MHz and the output 16 to 72 MHz
//! (DocID026415 table 42). PLLRDY rises tLOCK after PLLON, or after the input
//! is ready if that is later, and drops a few HSI cycles after PLLON clears.
//!
//! HSION, HSEON and PLLON may not be cleared while their clock is the system
//! clock or is asked for as one, directly or through the PLL (sections 9.2.6
//! and 9.4.1), nor HSION while the HSI clocks an I2C (see [`crate::i2c`]).
//! Clearing HSION stops the HSI: HSIRDY drops six of its cycles later. HSEON
//! runs the HSE from the crystal on OSC_IN and OSC_OUT, or with HSEBYP from a
//! clock on OSC_IN (see [`crate::crystal`] and [`crate::bypass`]). HSERDY drops
//! six of its cycles after HSEON is cleared.
//!
//! RCC_CIR enables the clock ready interrupts, has their flags and clears
//! them. A flag rises when its clock becomes ready while its enable is set, and
//! RCC requests its interrupt while a flag is set.
//!
//! The enable registers switch the clock gates of the peripherals, from
//! [`Description::gates`], and the reset registers hold peripherals in reset
//! (see [`crate::peripheral_reset`]). RCC_AHBENR's FLITFEN and SRAMEN clock the
//! flash interface and the SRAM in Sleep mode only (section 9.4.6), which the
//! model does not follow: clearing either is a fault.
//!
//! RCC_CSR has the reset flags, which only a power reset clears, and switches
//! the LSI (section 9.4.10): see [`crate::lsi`]. Section 9.1.2 has every source
//! of a system reset "act on the NRST pin", so each sets PINRSTF too. A power
//! reset sets PORRSTF, as the reset value has it, and V18PWRRSTF, which the
//! reset value leaves out: a revision Y STM32F303RET6 on a NUCLEO-F303RE reads
//! RCC_CSR as 0x0C80_0000 after power-on, and 0x1400_0000 after a software
//! reset. RMVF clears the flags, and reads 0 on that chip.
// TODO: measure on hardware which flags an IWDG and a WWDG reset set.
//!
//! RCC_BDCR is in the RTC domain, which only a power-on reset or BDRST resets
//! (section 9.1.3). It runs the LSE from the crystal on OSC32_IN and OSC32_OUT,
//! selects RTCCLK and enables it. Its LSEON, LSEBYP, RTCSEL and RTCEN take
//! writes only while PWR_CR's DBP allows them (section 9.4.9), and ignore them
//! otherwise: see [`Shared::dbp`]. RTCSEL is kept once set, until the domain is
//! reset.
// TODO: measure on hardware whether LSEDRV and BDRST take writes while DBP is
// clear. Section 9.4.9 names only the four bits above. The model refuses a
// change of either then.
//!
//! RCC_CFGR3 selects the kernel clocks of the U(S)ARTs, the I2Cs and the
//! timers. Those of reset, PCLK for a U(S)ART and the HSI for an I2C, are
//! kept. Others are a fault, for now.
//!
//! Not modelled, and a fault: the clock security system, the clock output MCO,
//! trimming the HSI, the LSE's bypass, HSE/32 as RTCCLK, Stop and Standby mode,
//! the HSE or the LSE without a crystal that it takes on its pins or a clock
//! for a bypassed HSE, setting HSEON, HSION or LSEON again before its ready
//! flag drops, an RTC domain reset while the LSE runs or LSERDY is set, a write
//! to RCC_BDCR's RTC bits while BDRST holds the domain in reset, an HCLK that
//! is not a whole number of hertz, reserved values, and setting reserved bits.
//! USBPRE, I2SSRC, MCOPRE, PLLNODIV and the ADC prescalers of RCC_CFGR2 are
//! kept, for when their users have models.
// TODO: measure on hardware the wait states of RCC_CFGR during a switch, and
// of successive accesses to RCC_BDCR and RCC_CSR (sections 9.4.2, 9.4.9 and
// 9.4.10). The model inserts none.
//!
//! HSICAL differs from chip to chip, and the reset value leaves it undefined
//! (section 9.4.1). The model reads it as 0. A revision Y STM32F303RET6 on a
//! NUCLEO-F303RE reads 0x61, the same after every reset and a power cycle.
// TODO: read HSICAL on a second chip, to see whether it differs.

use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use super::{RTC_DOMAIN_RESET, RtcClock, RtcDomain, lanes};
use crate::bypass::{self, Bypass};
use crate::crystal::{self, Accepts};
use crate::gate::{self, Gate};
use crate::oscillator::{Oscillator, Requester};
use crate::peripheral_reset::{self, PeripheralResets};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

const CR: u32 = 0x00;
const CFGR: u32 = 0x04;
const CIR: u32 = 0x08;
const APB2RSTR: u32 = 0x0C;
const APB1RSTR: u32 = 0x10;
const AHBENR: u32 = 0x14;
const BDCR: u32 = 0x20;
const CSR: u32 = 0x24;
const AHBRSTR: u32 = 0x28;
const CFGR2: u32 = 0x2C;
const CFGR3: u32 = 0x30;

// RCC_CR, section 9.4.1.
const HSION: u32 = 1 << 0;
const HSIRDY: u32 = 1 << 1;
const HSITRIM: u32 = 0b1_1111 << 3;
const HSICAL: u32 = 0xFF << 8;
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
const HSEBYP: u32 = 1 << 18;
const CSSON: u32 = 1 << 19;
const PLLON: u32 = 1 << 24;
const PLLRDY: u32 = 1 << 25;
const CR_BITS: u32 =
    HSION | HSIRDY | HSITRIM | HSICAL | HSEON | HSERDY | HSEBYP | CSSON | PLLON | PLLRDY;
/// HSITRIM's value after reset, "16, which, when added to the HSICAL value,
/// should trim the HSI to 8 MHz ± 1%".
const HSITRIM_RESET: u32 = 16 << 3;
/// RCC_CR after reset, with HSICAL at 0: the HSI on and ready.
const CR_RESET: u32 = HSITRIM_RESET | HSIRDY | HSION;

// RCC_CFGR, section 9.4.2.
const SW: u32 = 0b11;
const SWS: u32 = 0b11 << 2;
const HPRE: u32 = 0b1111 << 4;
const PPRE1: u32 = 0b111 << 8;
const PPRE2: u32 = 0b111 << 11;
const PLLSRC: u32 = 0b11 << 15;
const PLLXTPRE: u32 = 1 << 17;
const PLLMUL: u32 = 0b1111 << 18;
const USBPRE: u32 = 1 << 22;
const I2SSRC: u32 = 1 << 23;
const MCO: u32 = 0b111 << 24;
const MCOPRE: u32 = 0b111 << 28;
const PLLNODIV: u32 = 1 << 31;
/// The bits RCC_CFGR keeps but SW, SWS and PLLXTPRE.
const CFGR_KEPT: u32 = HPRE | PPRE1 | PPRE2 | PLLSRC | PLLMUL | USBPRE | I2SSRC | MCOPRE | PLLNODIV;
/// What the PLL may not change in while it runs.
const PLL_CONFIGURATION: u32 = PLLSRC | PLLXTPRE | PLLMUL;
/// PLLSRC's values: HSI/2, the HSI through PREDIV, and the HSE through it.
const PLLSRC_HSI_2: u32 = 0b00 << 15;
const PLLSRC_HSI: u32 = 0b01 << 15;
const PLLSRC_HSE: u32 = 0b10 << 15;

/// SW's and SWS's values.
const HSI: u32 = 0b00;
const HSE: u32 = 0b01;
const PLL: u32 = 0b10;

// RCC_CIR, section 9.4.3: the flags, their enables 8 bits up and their clears
// 16 bits up.
const LSIRDYF: u32 = 1 << 0;
const LSERDYF: u32 = 1 << 1;
const HSIRDYF: u32 = 1 << 2;
const HSERDYF: u32 = 1 << 3;
const PLLRDYF: u32 = 1 << 4;
const READY_FLAGS: u32 = LSIRDYF | LSERDYF | HSIRDYF | HSERDYF | PLLRDYF;
const CSSF: u32 = 1 << 7;
/// CSSC, which clears a flag that the model never sets.
const CSSC: u32 = 1 << 23;
const CIR_BITS: u32 = READY_FLAGS | CSSF | READY_FLAGS << 8 | READY_FLAGS << 16 | CSSC;

/// RCC_AHBENR's SRAMEN and FLITFEN, section 9.4.6, which act in Sleep mode
/// only.
const SLEEP_ENABLES: u32 = 1 << 2 | 1 << 4;

// RCC_BDCR, section 9.4.9.
const LSEON: u32 = 1 << 0;
const LSERDY: u32 = 1 << 1;
const LSEBYP: u32 = 1 << 2;
const LSEDRV: u32 = 0b11 << 3;
const RTCSEL: u32 = 0b11 << 8;
const RTCSEL_LSE: u32 = 0b01 << 8;
const RTCSEL_LSI: u32 = 0b10 << 8;
const RTCEN: u32 = 1 << 15;
const BDRST: u32 = 1 << 16;
const BDCR_BITS: u32 = LSEON | LSERDY | LSEBYP | LSEDRV | RTCSEL | RTCEN | BDRST;
/// The bits that DBP protects, section 9.4.9.
const PROTECTED: u32 = LSEON | LSEBYP | RTCSEL | RTCEN;
/// RCC_BDCR after an RTC domain reset: LSEDRV at 11, the "higher driving
/// capability (reset value)".
const BDCR_RESET: u32 = LSEDRV;

// RCC_CSR, section 9.4.10.
const LSION: u32 = 1 << 0;
const LSIRDY: u32 = 1 << 1;
const V18PWRRSTF: u32 = 1 << 23;
const RMVF: u32 = 1 << 24;
const OBLRSTF: u32 = 1 << 25;
const PINRSTF: u32 = 1 << 26;
const PORRSTF: u32 = 1 << 27;
const SFTRSTF: u32 = 1 << 28;
const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;
const LPWRRSTF: u32 = 1 << 31;
const RESET_FLAGS: u32 =
    V18PWRRSTF | OBLRSTF | PINRSTF | PORRSTF | SFTRSTF | IWDGRSTF | WWDGRSTF | LPWRRSTF;

// RCC_CFGR2, section 9.4.12.
const PREDIV: u32 = 0b1111;
const ADCPRES: u32 = 0b1_1111 << 4 | 0b1_1111 << 9;

// RCC_CFGR3, section 9.4.13, by what a value other than 0 selects.
const CFGR3_USARTS: [(u32, &str); 5] = [
    (0b11, "a USART1 kernel clock other than PCLK2 (RCC_CFGR3 USART1SW)"),
    (0b11 << 16, "a USART2 kernel clock other than PCLK1 (RCC_CFGR3 USART2SW)"),
    (0b11 << 18, "a USART3 kernel clock other than PCLK1 (RCC_CFGR3 USART3SW)"),
    (0b11 << 20, "a UART4 kernel clock other than PCLK1 (RCC_CFGR3 UART4SW)"),
    (0b11 << 22, "a UART5 kernel clock other than PCLK1 (RCC_CFGR3 UART5SW)"),
];
/// I2C1SW, I2C2SW and I2C3SW: SYSCLK and not the HSI.
const I2CSW: u32 = 0b111 << 4;
/// TIM1SW, TIM8SW, TIM15SW, TIM16SW, TIM17SW, TIM20SW, TIM2SW and TIM34SW: the
/// PLL and not PCLK2.
const TIMSW: u32 = 0b1111 << 8 | 1 << 13 | 1 << 15 | 0b11 << 24;
const CFGR3_BITS: u32 = 0b11 | 0b1111_1111 << 16 | I2CSW | TIMSW;

/// The HSI's frequency, section 9.2.2.
const HSI_HZ: u64 = 8_000_000;

/// From clearing PLLON to PLLRDY going low. RM0316 rev 10 section 9.2.3
/// says only to wait for it.
///
/// On a revision Y STM32F303RET6, with SYSCLK the HSI, the time is the same
/// whatever the PLL's input, and does not scale with HPRE. With HCLK SYSCLK,
/// the model reads PLLRDY as the chip does with 3 HSI cycles.
//
// With HCLK SYSCLK/2 and SYSCLK/4, the chip reads PLLRDY clear one core
// cycle before the model. All three fit 4 HSI cycles, with the RCC_CR read a
// cycle later after the store than the model has it.
const PLL_STOP: Time = Time::from_ps(3_000_000_000_000 / HSI_HZ);

/// fPLL_IN and fPLL_OUT, DocID026415 rev 5 table 42.
const PLL_IN: RangeInclusive<u64> = 1_000_000..=24_000_000;
const PLL_OUT: RangeInclusive<u64> = 16_000_000..=72_000_000;

/// PCLK1's highest frequency, section 9.2.
const PCLK1_MAX: u64 = 36_000_000;

/// The CPU clock's lowest frequency, ES0261 rev 5 section 2.1.2.
const HCLK_MIN: u64 = 100_000;

/// fHSE_ext, the clock a bypassed HSE takes: DocID026415 rev 5 table 36.
const BYPASS_HZ: RangeInclusive<u64> = 1_000_000..=32_000_000;

/// The HSE pulses that section 9.2.1 has counted after HSEON.
const HSE_PULSES: u64 = 512;

/// The HSE: DocID026415 rev 5 table 38 has fOSC_IN 4 to 32 MHz, and tSU(HSE)
/// 2 ms, typical.
const HSE_CRYSTAL: Accepts = Accepts {
    hz: 4_000_000..=32_000_000,
    refused: "a crystal outside the HSE's 4 to 32 MHz (RCC_CR HSEON)",
    ..crystal::HSE
};

/// The LSE. DocID026415 rev 5 table 39 has tSU(LSE) 2 s, typical, as
/// [`crystal::LSE`] does.
const LSE_CRYSTAL: Accepts = crystal::LSE;

/// The registers the model implements. The enable registers are the gates',
/// but RCC_AHBENR has more.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: CR, reset: Some(CR_RESET) },
    ModelledRegister { name: "CFGR", offset: CFGR, reset: Some(0) },
    ModelledRegister { name: "CIR", offset: CIR, reset: Some(0) },
    ModelledRegister { name: "APB2RSTR", offset: APB2RSTR, reset: Some(0) },
    ModelledRegister { name: "APB1RSTR", offset: APB1RSTR, reset: Some(0) },
    ModelledRegister { name: "AHBENR", offset: AHBENR, reset: Some(SLEEP_ENABLES) },
    ModelledRegister { name: "BDCR", offset: BDCR, reset: Some(BDCR_RESET) },
    ModelledRegister { name: "CSR", offset: CSR, reset: Some(POWER_ON_FLAGS) },
    ModelledRegister { name: "AHBRSTR", offset: AHBRSTR, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR3", offset: CFGR3, reset: Some(0) },
];

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

const RESERVED: &str = "setting a reserved bit in an RCC register";

/// The AHB prescaler's division factor.
fn hpre(cfgr: u32) -> u64 {
    match (cfgr & HPRE) >> 4 {
        0..=7 => 1,
        n @ 8..=11 => 1 << (n - 7),
        n => 1 << (n - 6),
    }
}

/// The division factor of the APB prescaler `field` of `cfgr`.
fn ppre(cfgr: u32, field: u32) -> u64 {
    match (cfgr & field) >> field.trailing_zeros() {
        0..=3 => 1,
        n => 1 << (n - 3),
    }
}

/// PLLMUL's factor: "PLL input clock x 2" to "x 16", with 1111 x 16 too.
fn pllmul(cfgr: u32) -> u64 {
    (u64::from((cfgr & PLLMUL) >> 18) + 2).min(16)
}

/// The reset flags that a power-on reset sets.
const POWER_ON_FLAGS: u32 = V18PWRRSTF | PORRSTF | PINRSTF;

/// The reset flags that a reset after `cause` sets.
fn flags(cause: Reset) -> u32 {
    match cause {
        Reset::PowerOn => POWER_ON_FLAGS,
        // RCC refuses Standby, and the F3 has no Shutdown.
        Reset::Standby | Reset::Shutdown => PORRSTF | PINRSTF,
        Reset::External => PINRSTF,
        Reset::Software => SFTRSTF | PINRSTF,
        Reset::Watchdog => IWDGRSTF | PINRSTF,
        Reset::WindowWatchdog => WWDGRSTF | PINRSTF,
        Reset::OptionBytes => OBLRSTF | PINRSTF,
        // No peripheral of an STM32 asks for a software brownout or power-on
        // reset, and a brown-out is a power-on reset there.
        Reset::BrownOut | Reset::SoftwareBrownout | Reset::SoftwarePowerOn => 0,
    }
}

/// A clock enable register and the gates behind its bits.
struct Enable {
    offset: u32,
    value: u32,
    /// The value after reset.
    reset: u32,
    gates: Vec<(u32, Gate)>,
}

/// The registers that choose the system clock and its frequency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Tree {
    /// RCC_CR but its ready flags.
    cr: u32,
    /// RCC_CFGR's bits but SW, SWS and PLLXTPRE.
    cfgr: u32,
    cfgr2: u32,
    /// The system clock in use, as SWS shows it.
    sws: u32,
}

impl Tree {
    const RESET: Tree = Tree { cr: CR_RESET & !HSIRDY, cfgr: 0, cfgr2: 0, sws: HSI };

    /// RCC_CFGR, with its PLLXTPRE from PREDIV, and `sw`.
    fn cfgr(self, sw: u32) -> u32 {
        self.cfgr | (self.cfgr2 & 1) << 17 | self.sws << 2 | sw
    }

    /// Whether the PLL runs, from the HSI, or else from the HSE.
    fn pll_from_hsi(self) -> Option<bool> {
        (self.cr & PLLON != 0).then_some(self.cfgr & PLLSRC != PLLSRC_HSE)
    }
}

pub struct Rcc {
    base: u32,
    names: Names,
    tree: Tree,
    /// RCC_CFGR's SW: the system clock asked for.
    sw: u32,
    cfgr3: u32,
    /// tSU(HSI), this chip's time from HSION to HSIRDY.
    hsi_start_up: Time,
    /// tLOCK, this chip's PLL lock time.
    ///
    /// The datasheet gives the maximum alone. A revision Y STM32F303RET6 locks
    /// well within it, and not in a fixed time: 53 µs to 16 MHz from 8 MHz, 80
    /// µs to 36 MHz from 4 MHz and 125 µs to 72 MHz from 8 MHz. To 16 MHz from
    /// 2 MHz it took 62 µs in one run and 77 µs in the next.
    pll_lock: Time,
    /// When PLLON was set, while it is.
    pll_since: Option<Time>,
    /// When the HSI is ready, while HSION is set.
    hsi_ready_at: Option<Time>,
    /// Until when HSIRDY stays set after HSION was last cleared.
    hsi_ready_until: Time,
    /// Until when PLLRDY stays set after PLLON was last cleared.
    pll_ready_until: Time,
    /// The HSE, once HSEON was set, with the crystal or the clock found then.
    hse: Option<Oscillator>,
    /// The clock on its pin, if it was switched on with HSEBYP set.
    bypass: Option<Bypass>,
    /// The LSE, once LSEON was set, with the crystal found then. RCC puts it
    /// back into what the peripherals share after a system reset.
    lse: Option<Oscillator>,
    /// RCC_CIR's enables, in the places of their flags.
    cier: u32,
    cifr: u32,
    /// When each enable of RCC_CIR was last set, by the bit of its flag.
    enabled_at: [Time; 5],
    /// The time each clock was last ready at that set its flag, by bit, so
    /// that clearing the flag does not set it again.
    flagged: [Option<Time>; 5],
    /// The cycle RCC waits for to set the next flag, if it waits.
    flag_wait: Option<u64>,
    /// RCC_BDCR but LSERDY.
    bdcr: u32,
    /// When the RTC domain was last reset, and when RTCEN was last set.
    rtc_reset_at: Time,
    rtc_enabled_at: Time,
    /// The driver of [`RTC_DOMAIN_RESET`], once `add` has made it, and whether
    /// it drives it high.
    rtc_reset: Option<(DriverId, bool)>,
    /// When the LSI started, while it clocks the RTC.
    lsi_since: Option<Time>,
    /// RCC_CSR but LSIRDY.
    csr: u32,
    enables: Vec<Enable>,
    resets: PeripheralResets,
    /// The interrupt line.
    irq: u32,
    waker: Option<Waker>,
}

/// Add the F3's RCC.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let mut rcc = Rcc::new(description, chip, cx);
    let net = cx.signal(RTC_DOMAIN_RESET);
    rcc.rtc_reset = Some((cx.sim.add_driver(net, Electrical::PLACEHOLDER), false));
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, rcc);
}

impl Rcc {
    /// RCC as after power-on.
    fn new(description: &PeripheralDescription, chip: &Description, cx: &Context) -> Rcc {
        let &[irq] = description.interrupts.as_slice() else { panic!("RCC has one interrupt") };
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
                    enables.push(Enable { offset, value: 0, reset, gates: vec![bit] });
                }
            }
        }
        let ahbenr = enables.iter_mut().find(|enable| enable.offset == AHBENR);
        ahbenr.expect("the F3 has gates in RCC_AHBENR").reset |= SLEEP_ENABLES;
        let mut rcc = Rcc {
            base: description.base,
            names: Names::new(description),
            tree: Tree::RESET,
            sw: HSI,
            cfgr3: 0,
            hsi_start_up: cx.hsi.start_up,
            pll_lock: cx.time("tLOCK"),
            pll_since: None,
            hsi_ready_at: Some(Time::ZERO),
            hsi_ready_until: Time::ZERO,
            pll_ready_until: Time::ZERO,
            hse: None,
            bypass: None,
            lse: None,
            cier: 0,
            cifr: 0,
            enabled_at: [Time::ZERO; 5],
            flagged: [None; 5],
            flag_wait: None,
            bdcr: BDCR_RESET,
            rtc_reset_at: Time::ZERO,
            rtc_enabled_at: Time::ZERO,
            rtc_reset: None,
            lsi_since: None,
            csr: flags(Reset::PowerOn),
            enables,
            resets: PeripheralResets::with(chip, &peripheral_reset::F3),
            irq,
            waker: None,
        };
        rcc.reset_enables();
        assert_eq!(rcc.hclk(rcc.tree), Ok(chip.reset_hz), "the chip starts at the reset clock");
        rcc
    }

    fn reset_enables(&mut self) {
        for enable in &mut self.enables {
            enable.value = enable.reset;
        }
    }

    fn hse_hz(&self) -> u64 {
        self.hse.as_ref().map_or(0, Oscillator::hz)
    }

    /// The PLL's input as a fraction of hertz.
    fn pll_input(&self, tree: Tree) -> (u64, u64) {
        let prediv = u64::from(tree.cfgr2 & PREDIV) + 1;
        match tree.cfgr & PLLSRC {
            PLLSRC_HSI_2 => (HSI_HZ, 2),
            PLLSRC_HSI => (HSI_HZ, prediv),
            _ => (self.hse_hz(), prediv),
        }
    }

    /// The PLL's output as a fraction of hertz.
    fn pll_output(&self, tree: Tree) -> (u64, u64) {
        let (hz, divider) = self.pll_input(tree);
        (hz * pllmul(tree.cfgr), divider)
    }

    /// SYSCLK's frequency as a fraction of hertz.
    fn sysclk(&self, tree: Tree) -> (u64, u64) {
        match tree.sws {
            HSE => (self.hse_hz(), 1),
            PLL => self.pll_output(tree),
            _ => (HSI_HZ, 1),
        }
    }

    /// HCLK's frequency.
    fn hclk(&self, tree: Tree) -> Result<u64, PeripheralFault> {
        let (hz, divider) = self.sysclk(tree);
        let divider = divider * hpre(tree.cfgr);
        if !hz.is_multiple_of(divider) {
            return refused("an HCLK frequency that is not a whole number of hertz");
        }
        Ok(hz / divider)
    }

    /// When the PLL locks, while PLLON is set: tLOCK after it and its input
    /// are on.
    fn pll_ready_at(&self) -> Option<Time> {
        let input = match self.tree.pll_from_hsi()? {
            true => self.hsi_ready_at?,
            false => self.hse.as_ref()?.ready_at()?,
        };
        Some(self.pll_since?.max(input) + self.pll_lock)
    }

    /// When the clock of RCC_CIR's flag `flag` is, or was, ready, while it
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

    /// LSERDY at `now`.
    fn lse_ready(&self, now: Time) -> bool {
        self.lse.as_ref().is_some_and(|lse| lse.ready(now))
    }

    /// `bit` if the clock of `flag` is ready at `now`, else 0.
    fn ready(&self, flag: u32, bit: u32, now: Time, shared: &Shared) -> u32 {
        match self.ready_at(flag, shared) {
            Some(at) if now >= at => bit,
            _ => 0,
        }
    }

    fn register(&self, offset: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        Ok(match offset {
            CR => {
                let hsirdy = if self.hsi_ready(now) { HSIRDY } else { 0 };
                let hserdy = if self.hse_ready(now) { HSERDY } else { 0 };
                let stopping = if now < self.pll_ready_until { PLLRDY } else { 0 };
                self.tree.cr | hsirdy | hserdy | self.ready(PLLRDYF, PLLRDY, now, shared) | stopping
            }
            CFGR => self.tree.cfgr(self.sw),
            CIR => self.cier << 8 | self.cifr,
            BDCR => self.bdcr | if self.lse_ready(now) { LSERDY } else { 0 },
            CSR => self.csr | self.ready(LSIRDYF, LSIRDY, now, shared),
            CFGR2 => self.tree.cfgr2,
            CFGR3 => self.cfgr3,
            _ => {
                let enable = self.enables.iter().find(|enable| enable.offset == offset);
                let value = enable.map(|enable| enable.value).or(self.resets.read(offset));
                return value.ok_or_else(|| self.names.no_model(offset));
            }
        })
    }

    /// Take a new clock tree, or refuse it and change nothing.
    fn switch(&mut self, tree: Tree, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let hz = self.hclk(tree)?;
        let (pclk1, pclk2) = (ppre(tree.cfgr, PPRE1), ppre(tree.cfgr, PPRE2));
        if hz / pclk1 > PCLK1_MAX {
            return refused("a PCLK1 above 36 MHz (RM0316 rev 10 section 9.2)");
        }
        if hz < HCLK_MIN {
            return refused("an HCLK below 100 kHz (ES0261 rev 5 section 2.1.2)");
        }
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        let changed = hz != clocks.hclk();
        let old = (clocks.apb_divider(), clocks.apb2_divider());
        let set = |clocks: &mut crate::clocks::Clocks| {
            clocks.set_apb_divider(pclk1)?;
            clocks.set_apb2_divider(pclk2)?;
            if changed { clocks.set_hclk(hz) } else { Ok(()) }
        };
        if let Err(fault) = set(clocks) {
            clocks.set_apb_divider(old.0).expect("it was allowed a moment ago");
            clocks.set_apb2_divider(old.1).expect("it was allowed a moment ago");
            return Err(fault);
        }
        if (pclk1, pclk2) != old {
            cx.shared_mut::<Shared>().gates.pclk_changed();
        }
        // With the bypassed HSE as SYSCLK, HCLK has its edges.
        match self.hse_edges(tree) {
            Some(phase) if changed || tree.sws != self.tree.sws => {
                cx.switch_clock(cx.cycle + 1, hz, phase);
            }
            None if changed => cx.set_frequency(cx.cycle, hz),
            _ => {}
        }
        self.tree = tree;
        Ok(())
    }

    /// An edge of the system clock of `tree` if it is the bypassed HSE, whose
    /// edges SYSCLK and HCLK then have.
    fn hse_edges(&self, tree: Tree) -> Option<Time> {
        self.hse.as_ref().filter(|_| self.bypass.is_some() && tree.sws == HSE)?.ready_at()
    }

    /// Switch the system clock to the one SW asks for, if it is ready, or
    /// have the chip poll RCC when it will be.
    fn follow_sw(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.sw == self.tree.sws {
            return Ok(());
        }
        let flag = match self.sw {
            HSE => HSERDYF,
            PLL => PLLRDYF,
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
    /// was set, and have the chip poll RCC when the next will.
    ///
    /// Section 9.4.3: each flag is "Set by hardware when" its clock "becomes
    /// stable and" its enable "is set". HSIRDYF only "in a response to setting
    /// the HSION", which the HSI's ready time after reset, before any enable
    /// can be set, satisfies.
    fn update_flags(&mut self, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut next: Option<Time> = None;
        for bit in 0..5 {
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

    /// Whether the system clock in use or asked for is `source`, directly or
    /// through the PLL, which runs from the HSI if `from_hsi`.
    fn clocks_system(&self, source: u32, pll_from_hsi: Option<bool>) -> bool {
        let through_pll = |sw| sw == PLL && pll_from_hsi == Some(source == HSI);
        [self.tree.sws, self.sw].into_iter().any(|sw| sw == source || through_pll(sw))
    }

    /// Take a new RCC_CR, section 9.4.1.
    fn write_cr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CR_BITS != 0 {
            return refused(RESERVED);
        }
        if value & CSSON != 0 {
            return refused("the clock security system (RCC_CR CSSON)");
        }
        if value & HSITRIM != HSITRIM_RESET {
            return refused("trimming the HSI (RCC_CR HSITRIM)");
        }
        let old = self.tree.cr;
        // "The HSEBYP bit can be written only if the HSE oscillator is
        // disabled." What becomes of another write is not said.
        if old & HSEON != 0 && (value ^ old) & HSEBYP != 0 {
            return refused("a change of RCC_CR's HSEBYP while HSEON is set");
        }
        let cr = value & (HSION | HSITRIM | HSEON | HSEBYP | PLLON);
        let (starts, stops) = (cr & !old, old & !cr);
        let tree = Tree { cr, ..self.tree };
        let pll = self.tree.pll_from_hsi();
        if stops & HSION != 0 && self.clocks_system(HSI, pll) {
            return refused("clearing HSION while the HSI clocks SYSCLK or is asked to");
        }
        if stops & HSION != 0 && cx.shared::<Shared>().clocks.hsi_held() {
            return refused("clearing HSION while the HSI clocks an I2C with PE set");
        }
        if stops & HSEON != 0 && self.clocks_system(HSE, pll) {
            return refused("clearing HSEON while the HSE clocks SYSCLK or is asked to");
        }
        if stops & PLLON != 0 && self.clocks_system(PLL, pll) {
            return refused("clearing PLLON while the PLL clocks SYSCLK or is asked to");
        }
        match tree.pll_from_hsi() {
            Some(true) if cr & HSION == 0 => {
                return refused("the PLL running from the HSI with HSION clear");
            }
            Some(false) if cr & HSEON == 0 => {
                return refused("the PLL running from the HSE with HSEON clear");
            }
            _ => {}
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let pll_ready = self.pll_ready_at().is_some_and(|at| now >= at);
        if starts & HSION != 0 && self.hsi_ready(now) {
            // TODO: measure on hardware: whether the oscillator starts again
            // from the beginning when HSION is set before HSIRDY drops.
            return refused("setting RCC_CR's HSION again before HSIRDY drops");
        }
        let found = match starts & HSEON {
            0 => None,
            _ => Some(self.find_hse(cr & HSEBYP != 0, now, cx)?),
        };
        if starts & PLLON != 0 {
            self.check_pll(tree, found.as_ref().map(|(hse, _)| hse.hz()))?;
        }
        if let Some((hse, bypass)) = found {
            (self.hse, self.bypass) = (Some(hse), bypass);
        }
        self.switch(tree, cx)?;
        if (starts | stops) & HSEON != 0
            && let Some(hse) = &mut self.hse
        {
            hse.request(Requester::Rcc, cr & HSEON != 0, now);
            self.give_hse_pins(cr & HSEON != 0, cx);
            self.watch_hse(cx);
        }
        if starts & HSION != 0 {
            self.hsi_ready_at = Some(now + self.hsi_start_up);
        } else if stops & HSION != 0 {
            if self.hsi_ready(now) {
                // "After the HSION bit is cleared, HSIRDY goes low after 6 HSI
                // oscillator clock cycles."
                self.hsi_ready_until = now + Time::from_ps(6_000_000_000_000 / HSI_HZ);
            }
            self.hsi_ready_at = None;
        }
        cx.shared_mut::<Shared>().clocks.hsi_ready_at = self.hsi_ready_at;
        if starts & PLLON != 0 {
            self.pll_since = Some(now);
        } else if stops & PLLON != 0 {
            if pll_ready {
                self.pll_ready_until = now + PLL_STOP;
            }
            self.pll_since = None;
        }
        self.follow_sw(cx)
    }

    /// Refuse a PLL that starts with `tree` outside its limits, the HSE at
    /// `hse` hertz if it starts with it.
    fn check_pll(&self, tree: Tree, hse: Option<u64>) -> Result<(), PeripheralFault> {
        let (hz, divider) = match (tree.cfgr & PLLSRC, hse) {
            (PLLSRC_HSE, Some(hz)) => (hz, u64::from(tree.cfgr2 & PREDIV) + 1),
            _ => self.pll_input(tree),
        };
        // Compared as fractions: hz / divider in the range.
        let within = |range: &RangeInclusive<u64>, hz: u64| {
            *range.start() * divider <= hz && hz <= *range.end() * divider
        };
        if !within(&PLL_IN, hz) {
            return refused("a PLL input outside 1 to 24 MHz (DocID026415 rev 5 table 42)");
        }
        if !within(&PLL_OUT, hz * pllmul(tree.cfgr)) {
            return refused("a PLL output outside 16 to 72 MHz (DocID026415 rev 5 table 42)");
        }
        Ok(())
    }

    /// The HSE, off, with its crystal, or with the clock on OSC_IN if it is
    /// bypassed, for setting HSEON at `now`.
    fn find_hse(
        &self,
        bypassed: bool,
        now: Time,
        cx: &mut BusCx,
    ) -> Result<(Oscillator, Option<Bypass>), PeripheralFault> {
        if self.hse_ready(now) {
            // TODO: measure on hardware: whether the oscillator starts again
            // from the beginning when HSEON is set before HSERDY drops.
            return refused("setting RCC_CR's HSEON again before HSERDY drops");
        }
        let shared = cx.shared::<Shared>();
        if bypassed {
            let pin = shared.hse_input.as_ref();
            let hz = (&BYPASS_HZ, HSE_PULSES);
            let (clock, hse, finding) = bypass::find(pin, &shared.inputs, cx.nets, hz, now)?;
            finding.into_iter().for_each(|finding| cx.report(finding));
            return Ok((hse, Some(clock)));
        }
        let (hse, findings) = HSE_CRYSTAL.find(shared.hse_pins.as_ref(), cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok((hse, None))
    }

    /// Give the HSE its pins, or only the one it has while it is bypassed, or
    /// give them back to the ports.
    fn give_hse_pins(&self, to_oscillator: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        match self.bypass {
            Some(_) => shared.give_hse_input(to_oscillator),
            None => shared.give_hse_pins(to_oscillator),
        }
    }

    /// Have the chip poll RCC when the clock of a bypassed HSE changes, while
    /// HSEON is set.
    fn watch_hse(&self, cx: &mut BusCx) {
        if let (true, Some(bypass), Some(waker)) =
            (self.tree.cr & HSEON != 0, self.bypass, &self.waker)
        {
            bypass.watch(2, waker, cx);
        }
    }

    /// Refuse a change of the clock of a bypassed HSE while HSEON is set.
    fn check_bypass(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        match self.bypass {
            Some(bypass) if self.tree.cr & HSEON != 0 => bypass.check(cx.nets),
            _ => Ok(()),
        }
    }

    /// Take a new RCC_CFGR, section 9.4.2.
    fn write_cfgr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CFGR_KEPT | MCO | PLLXTPRE | SW | SWS) != 0 {
            return refused(RESERVED);
        }
        if value & MCO != 0 {
            return refused("the clock output MCO (RCC_CFGR MCO)");
        }
        if value & PLLSRC == PLLSRC {
            return refused("a reserved PLLSRC value in RCC_CFGR");
        }
        let sw = value & SW;
        if sw == SW {
            return refused("SW = 11 in RCC_CFGR, which is not allowed");
        }
        let cfgr2 = self.tree.cfgr2 & !1 | (value & PLLXTPRE) >> 17;
        let tree = Tree { cfgr: value & CFGR_KEPT, cfgr2, ..self.tree };
        let changed = tree.cfgr(0) ^ self.tree.cfgr(0);
        if changed & PLL_CONFIGURATION != 0 && self.tree.cr & PLLON != 0 {
            return refused("a change of the PLL's configuration in RCC_CFGR while PLLON is set");
        }
        let old = (self.sw, self.tree);
        self.switch(tree, cx)?;
        self.sw = sw;
        let result = self.follow_sw(cx);
        if result.is_err() {
            self.sw = old.0;
            self.switch(old.1, cx).expect("it was allowed before");
        }
        result
    }

    /// Take a new RCC_CFGR2, section 9.4.12.
    fn write_cfgr2(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(PREDIV | ADCPRES) != 0 {
            return refused(RESERVED);
        }
        if (value ^ self.tree.cfgr2) & PREDIV != 0 && self.tree.cr & PLLON != 0 {
            return refused("a change of RCC_CFGR2's PREDIV while PLLON is set");
        }
        self.switch(Tree { cfgr2: value, ..self.tree }, cx)
    }

    /// Take a new RCC_CFGR3, section 9.4.13.
    fn write_cfgr3(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !CFGR3_BITS != 0 {
            return refused(RESERVED);
        }
        if let Some(&(_, what)) = CFGR3_USARTS.iter().find(|&&(field, _)| value & field != 0) {
            return refused(what);
        }
        if value & I2CSW != 0 {
            return refused("SYSCLK as an I2C kernel clock (RCC_CFGR3 I2CxSW)");
        }
        if value & TIMSW != 0 {
            return refused("the PLL as a timer's clock (RCC_CFGR3 TIMxSW)");
        }
        self.cfgr3 = value;
        Ok(())
    }

    /// Take the bits `mask` covers of a write of `value` to RCC_CIR, section
    /// 9.4.3: its enables, and the clears of its flags. The flags are
    /// read-only.
    fn write_cir(&mut self, mask: u32, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CIR_BITS != 0 {
            return refused(RESERVED);
        }
        self.update_flags(cx);
        let cier = (self.cier << 8 & !mask | value & mask) >> 8 & READY_FLAGS;
        let now = cx.clock.time_of_edge(cx.cycle);
        for bit in (0..5).filter(|bit| (cier & !self.cier) >> bit & 1 != 0) {
            self.enabled_at[bit] = now;
        }
        self.cier = cier;
        self.cifr &= !(value >> 16 & READY_FLAGS);
        Ok(())
    }

    /// The LSE, off, with its crystal.
    fn find_lse(&self, cx: &mut BusCx) -> Result<Oscillator, PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let pins = cx.shared::<Shared>().lse_pins.as_ref();
        let (lse, findings) = LSE_CRYSTAL.find(pins, cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok(lse)
    }

    /// Take a new RCC_BDCR, section 9.4.9.
    fn write_bdcr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !BDCR_BITS != 0 {
            return refused(RESERVED);
        }
        let mut value = value & !LSERDY;
        if !cx.shared::<Shared>().dbp {
            if (value ^ self.bdcr) & (LSEDRV | BDRST) != 0 {
                return refused(
                    "a change of RCC_BDCR's LSEDRV or BDRST while PWR_CR's DBP is clear",
                );
            }
            value = value & !PROTECTED | self.bdcr & PROTECTED;
        }
        if value & LSEBYP != 0 {
            return refused("the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if value & BDRST != 0 {
            if value & (RTCSEL | RTCEN | LSEON) != 0 {
                return refused(
                    "a write to RCC_BDCR's RTC domain bits while BDRST holds it in reset",
                );
            }
            if self.bdcr & LSEON != 0 || self.lse_ready(now) {
                return refused("an RTC domain reset while the LSE runs or LSERDY is set");
            }
            if self.bdcr & BDRST == 0 {
                self.reset_rtc_domain(cx);
            }
            // The domain's reset puts LSEDRV back.
            self.bdcr = BDRST | BDCR_RESET;
            self.publish_rtc(cx);
            return Ok(());
        }
        let selected = self.bdcr & RTCSEL;
        if selected != 0 && value & RTCSEL != selected {
            return refused(
                "a change of RCC_BDCR's RTCSEL once set, which only an RTC domain reset allows",
            );
        }
        if value & RTCSEL == RTCSEL {
            return refused("HSE/32 as the RTC clock (RCC_BDCR RTCSEL)");
        }
        let shared = cx.shared::<Shared>();
        let rtc_clock_changes = Rcc::rtc_clock(value) != Rcc::rtc_clock(self.bdcr)
            || (self.bdcr ^ value) & LSEON != 0 && Rcc::rtc_clock(value) == Some(RtcClock::Lse);
        if shared.rtc_needs_clock && rtc_clock_changes {
            return refused("a change of RTCCLK in RCC_BDCR while the RTC needs its edges");
        }
        let changed = value ^ self.bdcr;
        if changed & LSEON != 0 {
            if value & LSEON != 0 {
                if self.lse_ready(now) {
                    // TODO: measure on hardware: whether the oscillator starts
                    // again from the beginning when LSEON is set before LSERDY
                    // drops.
                    return refused("setting RCC_BDCR's LSEON again before LSERDY drops");
                }
                self.lse = Some(self.find_lse(cx)?);
            }
            if let Some(lse) = &mut self.lse {
                lse.request(Requester::Rcc, value & LSEON != 0, now);
            }
            let shared = cx.shared_mut::<Shared>();
            shared.lse.clone_from(&self.lse);
            shared.give_lse_pins(value & LSEON != 0);
        }
        if changed & value & RTCEN != 0 {
            self.rtc_enabled_at = now;
        }
        self.bdcr = value;
        self.publish_rtc(cx);
        Ok(())
    }

    /// The clock that RTCSEL selects in `bdcr`, if one.
    fn rtc_clock(bdcr: u32) -> Option<RtcClock> {
        match bdcr & RTCSEL {
            RTCSEL_LSE => Some(RtcClock::Lse),
            RTCSEL_LSI => Some(RtcClock::Lsi),
            0 => None,
            _ => Some(RtcClock::Hse),
        }
    }

    /// Reset the RTC domain, and wake the peripherals in it to see it.
    fn reset_rtc_domain(&mut self, cx: &mut BusCx) {
        self.rtc_reset_at = cx.clock.time_of_edge(cx.cycle);
        if let Some((driver, high)) = &mut self.rtc_reset {
            *high = !*high;
            cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
        }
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

    /// Tell the peripherals the RTC domain, and ask for the LSI while it
    /// clocks the RTC.
    fn publish_rtc(&mut self, cx: &mut BusCx) {
        let domain = self.rtc_domain();
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        let wanted = domain.enabled && domain.source == Some(RtcClock::Lsi);
        shared.lsi.request(Requester::Rtc, wanted, now);
        self.lsi_since = if wanted { shared.lsi.started() } else { None };
        shared.rtc = domain;
    }

    /// Write the bits `mask` covers of RCC_CSR, section 9.4.10. RMVF clears the
    /// reset flags, and LSION switches the LSI. The flags and LSIRDY are
    /// read-only.
    fn write_csr(&mut self, mask: u32, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(RESET_FLAGS | RMVF | LSIRDY | LSION) != 0 {
            return refused(RESERVED);
        }
        if mask & LSION != 0 {
            self.csr = self.csr & !LSION | value & LSION;
            let now = cx.clock.time_of_edge(cx.cycle);
            cx.shared_mut::<Shared>().lsi.request(Requester::Rcc, value & LSION != 0, now);
        }
        if mask & value & RMVF != 0 {
            self.csr &= !RESET_FLAGS;
        }
        Ok(())
    }

    /// Take a new value of the enable register at `offset`.
    fn write_enable(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(enable) = self.enables.iter_mut().find(|enable| enable.offset == offset) else {
            return Err(self.names.no_model(offset));
        };
        let fixed = if offset == AHBENR { SLEEP_ENABLES } else { 0 };
        if value & fixed != fixed {
            return refused(
                "stopping the clock of the flash interface or the SRAM in Sleep mode (RCC_AHBENR \
                 FLITFEN or SRAMEN)",
            );
        }
        let mask = enable.gates.iter().fold(fixed, |mask, (bit, _)| mask | bit);
        if value & !mask != 0 {
            return refused("setting a reserved bit in an RCC clock enable register");
        }
        // TODO: check on hardware how many cycles pass before a newly clocked
        // peripheral can be accessed. The model allows it at once.
        let gates = enable.gates.iter().map(|&(bit, gate)| (gate, value & bit != 0));
        gate::switch(&gates.collect::<Vec<_>>(), cx)?;
        enable.value = value;
        Ok(())
    }

    fn write_register(
        &mut self,
        offset: u32,
        mask: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            CIR => return self.write_cir(mask, value, cx),
            CSR => return self.write_csr(mask, value, cx),
            _ => {}
        }
        // A narrow write keeps the other bytes as they read.
        let new = self.register(offset, cx)? & !mask | value;
        match offset {
            CR => self.write_cr(new, cx),
            CFGR => self.write_cfgr(new, cx),
            CFGR2 => self.write_cfgr2(new, cx),
            CFGR3 => self.write_cfgr3(new),
            BDCR => self.write_bdcr(new, cx),
            APB2RSTR | APB1RSTR | AHBRSTR => self.resets.write(offset, new, cx),
            _ => self.write_enable(offset, new, cx),
        }
    }
}

/// RCC takes words, half-words and bytes (section 9.4).
impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        self.update_flags(cx);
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
        self.write_register(offset & !3, mask, value << shift & mask, cx)?;
        // The write may have started a clock whose flag RCC waits for.
        self.update_flags(cx);
        Ok(())
    }
}

/// The system clock switches when the clock SW asks for becomes ready.
impl Peripheral for Rcc {
    fn poll(&mut self, cx: &mut BusCx) {
        if let Err(fault) = self.check_bypass(cx).and_then(|()| self.follow_sw(cx)) {
            cx.fault(fault);
        }
        self.watch_hse(cx);
        self.update_flags(cx);
    }

    fn sleep(&mut self, mode: Option<u32>, _cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            Some(_) => {
                refused("Stop or Standby mode, whose clocks RCC of the STM32F3 does not model")
            }
            None => Ok(()),
        }
    }

    /// The clock ready interrupt, while a flag is set.
    // TODO: measure on hardware whether clearing an enable of RCC_CIR withdraws
    // the request of a flag that is set. The model requests the interrupt
    // while any flag is set.
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.cifr != 0 { 1 << self.irq } else { 0 }
    }

    fn set_waker(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// The registers go back to their reset values. The clock tree and the
    /// gates are shared, and the chip puts those back itself.
    ///
    /// Section 9.4.10: RCC_CSR is "reset by system Reset, except reset flags by
    /// power Reset only". Section 9.4.9: RCC_BDCR is reset only with the RTC
    /// domain, which a power-on reset resets (section 9.1.3). Other resets keep
    /// it, and the LSI while the RTC asks for it.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if matches!(cause, Reset::Standby | Reset::Shutdown) {
            return refused("a reset out of Standby mode, which RCC of the STM32F3 does not model");
        }
        if cause == Reset::PowerOn {
            self.bdcr = BDCR_RESET;
            self.csr = 0;
            self.rtc_reset_at = cx.clock.time_of_edge(cx.cycle);
            self.lsi_since = None;
            self.lse = None;
        } else {
            let shared = cx.shared_mut::<Shared>();
            shared.lse.clone_from(&self.lse);
            shared.give_lse_pins(self.bdcr & LSEON != 0);
            if let Some(started) = self.lsi_since {
                shared.lsi.resume(Requester::Rtc, started);
            }
        }
        cx.shared_mut::<Shared>().rtc = self.rtc_domain();
        self.csr = self.csr & RESET_FLAGS | flags(cause);
        (self.hse, self.bypass) = (None, None);
        (self.tree, self.sw, self.cfgr3) = (Tree::RESET, HSI, 0);
        (self.pll_since, self.hsi_ready_at, self.hsi_ready_until) =
            (None, Some(Time::ZERO), Time::ZERO);
        cx.shared_mut::<Shared>().clocks.hsi_ready_at = self.hsi_ready_at;
        self.pll_ready_until = Time::ZERO;
        (self.cier, self.cifr) = (0, 0);
        // The chip has forgotten RCC's waits.
        (self.flagged, self.flag_wait) = ([None; 5], None);
        self.reset_enables();
        self.resets.reset();
        Ok(())
    }
}

#[cfg(test)]
mod tests;
