//! Reset and clock control on the STM32F4: RM0383 rev 4 chapter 6, as on the
//! STM32F411xC/E, with the limits of DS10314 rev 8, its datasheet.
//!
//! The system clock after reset is the 16 MHz HSI (section 6.2.6). RCC_CFGR's
//! SW asks for the HSI, the HSE or the PLL, and SWS shows the one in use, which
//! follows SW once the clock asked for is ready. HCLK is SYSCLK divided by the
//! AHB prescaler, PCLK1 and PCLK2 are HCLK divided by the APB1 and APB2
//! prescalers (section 6.3.3). HCLK and PCLK2 may not exceed 100 MHz, nor PCLK1
//! 50 MHz (section 6.2). HCLK is limited too by the regulator's voltage scale,
//! to 64, 84 or 100 MHz, which PWR_CR's VOS selects while the PLL is on and is
//! scale 3 while it is off (section 5.4.1): see `crate::pwr::f4`. The flash's
//! wait states limit it by the supply voltage: see `crate::flash::f4`.
//!
//! The PLL divides the HSI or the HSE by PLLM, multiplies that by PLLN in its
//! VCO, and divides the VCO's output by PLLP for SYSCLK (section 6.3.2). As
//! PLLON is set, its input has to be 0.95 to 2.10 MHz, the VCO's output 100 to
//! 432 MHz and its own 24 to 100 MHz (DS10314 table 41). Section 6.3.2 has the
//! input at 1 to 2 MHz, and the datasheet decides. PLLQ divides the VCO's
//! output for USB and SDIO, which have no models: only its "wrong
//! configuration" is refused. RCC_PLLCFGR may change only while PLLON is clear.
//! PLLRDY rises this chip's tLOCK after PLLON, or after the input is ready if
//! that is later, whatever the VCO's frequency is, and drops a few HSI cycles
//! after PLLON clears. An STM32F411RET6 locks in 71 to 140 µs: later with an
//! input of 1 MHz than of 2 MHz, and later the faster the VCO is.
//!
//! HSION, HSEON and PLLON may not be cleared while their clock is the system
//! clock or is asked for as one, directly or through the PLL (sections 6.2.6
//! and 6.3.1). Clearing HSION stops the HSI: HSIRDY drops six of its cycles
//! later. HSEON runs the HSE from the crystal on OSC_IN and OSC_OUT, or with
//! HSEBYP from a clock on OSC_IN (see [`crate::crystal`] and
//! [`crate::bypass`]). OSC_OUT is no GPIO pin then either (ES0287 rev 6
//! section 2.2.15), so a port may not drive or pull it. HSERDY drops six of its
//! cycles after HSEON is cleared. Of the resets, only a power-on reset clears
//! HSEBYP.
//!
//! RCC_CIR enables the clock ready interrupts, has their flags and clears
//! them. A flag rises when its clock becomes ready while its enable is set, and
//! RCC requests its interrupt while a flag is set. PLLI2S never runs, so its
//! flag never rises.
//!
//! The enable registers switch the clock gates of the peripherals, from
//! [`Description::gates`], and the reset registers hold peripherals in reset
//! (see [`crate::peripheral_reset`]). The registers for the clocks in Sleep
//! mode, such as RCC_AHB1LPENR, keep their reset values, as the model does not
//! stop a clock there: changing one is a fault.
//!
//! A peripheral can be accessed as soon as its clock is enabled. ES0287 rev 6
//! section 2.2.7 asks for a delay of 2 AHB cycles, or 1 + the APB prescaler,
//! but an STM32F411RET6 took a write right after its clock was enabled.
//!
//! RCC_CSR has the reset flags, which only a power reset clears, and switches
//! the LSI (section 6.3.18): see [`crate::lsi`]. Section 6.1.2 has the reset
//! sources "act on the NRST pin", so each sets PINRSTF too. RMVF clears the
//! flags.
//!
//! RCC_BDCR is in the backup domain, which only a power-on reset or BDRST
//! resets (section 6.1.3). It runs the LSE from the crystal on OSC32_IN and
//! OSC32_OUT, selects RTCCLK and enables it. It takes writes only while
//! PWR_CR's DBP allows them, and ignores them otherwise (section 5.4.1): see
//! [`Shared::dbp`]. RTCSEL is kept once set, until the domain is reset.
//!
//! The timers run on HCLK with their APB's prescaler at 1, else on twice PCLK.
//! With RCC_DCKCFGR's TIMPRE set, they run on HCLK with it at 1 or 2, else on
//! four times PCLK (section 6.2). TIMPRE may change only while no peripheral
//! counts PCLK cycles.
//!
//! RCC_CFGR puts clocks out on the pins MCO1 and MCO2: see `outputs.rs`.
//!
//! Not modelled, and a fault: PLLI2S, the PLL's spread spectrum (RCC_SSCGR),
//! the clock security system, trimming the HSI, the LSE's bypass, the HSE as
//! RTCCLK, Stop and Standby mode, the HSE or the LSE without a crystal that it
//! takes on its pins or a clock for a bypassed HSE, setting HSEON, HSION or
//! LSEON again before its ready flag drops, a backup domain reset while the LSE
//! runs or LSERDY is set, an HCLK that is not a whole number of hertz, reserved
//! values, and setting reserved bits.
//! RTCPRE and I2SSRC are kept, for when their users have models.
// TODO: measure on hardware the wait states of RCC_CFGR during a switch, and
// of successive accesses to RCC_BDCR and RCC_CSR (sections 6.3.3, 6.3.17 and
// 6.3.18). The model inserts none.
//!
//! HSICAL differs from chip to chip, and the reset value leaves it undefined
//! (section 6.3.1). The model reads it as 0.

use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::sim::{Rate, Time};

use super::{RTC_DOMAIN_RESET, RtcClock, RtcDomain, lanes};
use crate::bypass::{self, Bypass};
use crate::crystal::{self, Accepts};
use crate::gate::{self, Gate};
use crate::hsi::Hsi;
use crate::mco::Output;
use crate::oscillator::{Oscillator, Requester};
use crate::peripheral_reset::{self, PeripheralResets};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, supply};

const CR: u32 = 0x00;
const PLLCFGR: u32 = 0x04;
const CFGR: u32 = 0x08;
const CIR: u32 = 0x0C;
const AHB1RSTR: u32 = 0x10;
const AHB2RSTR: u32 = 0x14;
const APB1RSTR: u32 = 0x20;
const APB2RSTR: u32 = 0x24;
const AHB1LPENR: u32 = 0x50;
const AHB2LPENR: u32 = 0x54;
const APB1LPENR: u32 = 0x60;
const APB2LPENR: u32 = 0x64;
const BDCR: u32 = 0x70;
const CSR: u32 = 0x74;
const DCKCFGR: u32 = 0x8C;

// RCC_CR, section 6.3.1.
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
const PLLI2SON: u32 = 1 << 26;
const PLLI2SRDY: u32 = 1 << 27;
const CR_BITS: u32 = HSION
    | HSIRDY
    | HSITRIM
    | HSICAL
    | HSEON
    | HSERDY
    | HSEBYP
    | CSSON
    | PLLON
    | PLLRDY
    | PLLI2SON
    | PLLI2SRDY;
/// HSITRIM's value after reset, 16 (section 6.3.1).
const HSITRIM_RESET: u32 = 16 << 3;
/// RCC_CR after reset, with HSICAL at 0: the HSI on and ready.
const CR_RESET: u32 = HSITRIM_RESET | HSIRDY | HSION;

// RCC_PLLCFGR, section 6.3.2.
const PLLM: u32 = 0b11_1111;
const PLLN: u32 = 0b1_1111_1111 << 6;
const PLLP: u32 = 0b11 << 16;
const PLLSRC: u32 = 1 << 22;
const PLLQ: u32 = 0b1111 << 24;
/// PLLQ 4, PLLN 192 and PLLM 16. Bit 29, which is reserved, is 1.
const PLLCFGR_RESET: u32 = 0x2400_3010;
/// The reserved bit 29, which keeps what is written, as on an STM32F411RET6.
const PLLCFGR_BIT_29: u32 = 1 << 29;

// RCC_CFGR, section 6.3.3.
const SW: u32 = 0b11;
const SWS: u32 = 0b11 << 2;
const HPRE: u32 = 0b1111 << 4;
const PPRE1: u32 = 0b111 << 10;
const PPRE2: u32 = 0b111 << 13;
const RTCPRE: u32 = 0b1_1111 << 16;
const MCO1: u32 = 0b11 << 21;
const I2SSRC: u32 = 1 << 23;
const MCO1PRE: u32 = 0b111 << 24;
const MCO2PRE: u32 = 0b111 << 27;
const MCO2: u32 = 0b11 << 30;
const MCO: u32 = MCO1 | MCO1PRE | MCO2 | MCO2PRE;
/// The bits RCC_CFGR keeps but SW and SWS.
const CFGR_KEPT: u32 = HPRE | PPRE1 | PPRE2 | RTCPRE | I2SSRC | MCO;

/// SW's and SWS's values.
const HSI: u32 = 0b00;
const HSE: u32 = 0b01;
const PLL: u32 = 0b10;

// RCC_CIR, section 6.3.4: the flags, their enables 8 bits up and their clears
// 16 bits up.
const LSIRDYF: u32 = 1 << 0;
const LSERDYF: u32 = 1 << 1;
const HSIRDYF: u32 = 1 << 2;
const HSERDYF: u32 = 1 << 3;
const PLLRDYF: u32 = 1 << 4;
const PLLI2SRDYF: u32 = 1 << 5;
const READY_FLAGS: u32 = LSIRDYF | LSERDYF | HSIRDYF | HSERDYF | PLLRDYF | PLLI2SRDYF;
const CSSF: u32 = 1 << 7;
/// CSSC, which clears a flag that the model never sets.
const CSSC: u32 = 1 << 23;
const CIR_BITS: u32 = READY_FLAGS | CSSF | READY_FLAGS << 8 | READY_FLAGS << 16 | CSSC;

/// The registers of the clocks in Sleep mode, sections 6.3.13 to 6.3.16, with
/// their reset values, two of which are an STM32F411RET6's: see `rcc.toml`.
const LOW_POWER_ENABLES: [(u32, u32); 4] = [
    (AHB1LPENR, 0x0061_909F),
    (AHB2LPENR, 0x0000_0080),
    (APB1LPENR, 0x10E2_C80F),
    (APB2LPENR, 0x0017_7931),
];

// RCC_BDCR, section 6.3.17.
const LSEON: u32 = 1 << 0;
const LSERDY: u32 = 1 << 1;
const LSEBYP: u32 = 1 << 2;
const LSEMOD: u32 = 1 << 3;
const RTCSEL: u32 = 0b11 << 8;
const RTCSEL_LSE: u32 = 0b01 << 8;
const RTCSEL_LSI: u32 = 0b10 << 8;
const RTCEN: u32 = 1 << 15;
const BDRST: u32 = 1 << 16;
const BDCR_BITS: u32 = LSEON | LSERDY | LSEBYP | LSEMOD | RTCSEL | RTCEN | BDRST;

// RCC_CSR, section 6.3.18.
const LSION: u32 = 1 << 0;
const LSIRDY: u32 = 1 << 1;
const RMVF: u32 = 1 << 24;
const BORRSTF: u32 = 1 << 25;
const PINRSTF: u32 = 1 << 26;
const PORRSTF: u32 = 1 << 27;
const SFTRSTF: u32 = 1 << 28;
const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;
const LPWRRSTF: u32 = 1 << 31;
const RESET_FLAGS: u32 = BORRSTF | PINRSTF | PORRSTF | SFTRSTF | IWDGRSTF | WWDGRSTF | LPWRRSTF;

/// RCC_DCKCFGR's TIMPRE, section 6.3.21.
const TIMPRE: u32 = 1 << 24;

/// The HSI cycles from clearing PLLON to PLLRDY going low, as on the STM32F3.
/// RM0383 rev 4 does not say. On an STM32F411RET6, the first read after the
/// write still has PLLRDY set, and sometimes the second.
const PLL_STOP: u64 = 3;

/// fPLL_IN, fVCO_OUT and fPLL_OUT, DS10314 rev 8 table 41.
const PLL_IN: RangeInclusive<u64> = 950_000..=2_100_000;
const VCO_OUT: RangeInclusive<u64> = 100_000_000..=432_000_000;
const PLL_OUT: RangeInclusive<u64> = 24_000_000..=100_000_000;

/// PCLK1's highest frequency, section 6.2.
const PCLK1_MAX: u64 = 50_000_000;

/// fHSE_ext, the clock a bypassed HSE takes: DS10314 rev 8 table 35.
const BYPASS_HZ: RangeInclusive<u64> = 1_000_000..=50_000_000;

/// The HSE: DS10314 rev 8 table 37 has fOSC_IN 4 to 26 MHz, and tSU(HSE) 2 ms,
/// typical.
const HSE_CRYSTAL: Accepts = Accepts {
    hz: 4_000_000..=26_000_000,
    refused: "a crystal outside the HSE's 4 to 26 MHz (RCC_CR HSEON)",
    ..crystal::HSE
};

/// The LSE. DS10314 rev 8 table 38 has tSU(LSE) 2 s, typical, as
/// [`crystal::LSE`] does.
const LSE_CRYSTAL: Accepts = crystal::LSE;

/// The registers the model implements, but the enable registers, which are the
/// gates'.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: CR, reset: Some(CR_RESET) },
    ModelledRegister { name: "PLLCFGR", offset: PLLCFGR, reset: Some(PLLCFGR_RESET) },
    ModelledRegister { name: "CFGR", offset: CFGR, reset: Some(0) },
    ModelledRegister { name: "CIR", offset: CIR, reset: Some(0) },
    ModelledRegister { name: "AHB1RSTR", offset: AHB1RSTR, reset: Some(0) },
    ModelledRegister { name: "AHB2RSTR", offset: AHB2RSTR, reset: Some(0) },
    ModelledRegister { name: "APB1RSTR", offset: APB1RSTR, reset: Some(0) },
    ModelledRegister { name: "APB2RSTR", offset: APB2RSTR, reset: Some(0) },
    ModelledRegister { name: "AHB1LPENR", offset: AHB1LPENR, reset: Some(0x0061_909F) },
    ModelledRegister { name: "AHB2LPENR", offset: AHB2LPENR, reset: Some(0x0000_0080) },
    ModelledRegister { name: "APB1LPENR", offset: APB1LPENR, reset: Some(0x10E2_C80F) },
    ModelledRegister { name: "APB2LPENR", offset: APB2LPENR, reset: Some(0x0017_7931) },
    ModelledRegister { name: "BDCR", offset: BDCR, reset: Some(0) },
    ModelledRegister { name: "CSR", offset: CSR, reset: Some(POWER_ON_FLAGS) },
    ModelledRegister { name: "DCKCFGR", offset: DCKCFGR, reset: Some(0) },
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

/// PLLN's factor.
fn plln(pllcfgr: u32) -> u64 {
    u64::from((pllcfgr & PLLN) >> 6)
}

/// PLLP's divisor: 2, 4, 6 or 8.
fn pllp(pllcfgr: u32) -> u64 {
    (u64::from((pllcfgr & PLLP) >> 16) + 1) * 2
}

/// The highest HCLK frequency in the regulator's voltage scale `scale`, from 1:
/// section 5.4.1.
fn scale_max(scale: u32) -> u64 {
    match scale {
        1 => 100_000_000,
        2 => 84_000_000,
        _ => 64_000_000,
    }
}

/// How many clocks have a flag in RCC_CIR.
const FLAGS: usize = READY_FLAGS.count_ones() as usize;

/// The reset flags that a power-on reset sets.
const POWER_ON_FLAGS: u32 = PORRSTF | PINRSTF | BORRSTF;

/// The reset flags that a reset after `cause` sets.
fn flags(cause: Reset) -> u32 {
    match cause {
        // RCC refuses Standby, and the F4 has no Shutdown.
        Reset::PowerOn | Reset::Standby | Reset::Shutdown => POWER_ON_FLAGS,
        Reset::External => PINRSTF,
        Reset::Software => SFTRSTF | PINRSTF,
        Reset::Watchdog => IWDGRSTF | PINRSTF,
        Reset::WindowWatchdog => WWDGRSTF | PINRSTF,
        // No peripheral of the F4 asks for another, and a brown-out is a
        // power-on reset there.
        _ => 0,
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
    pllcfgr: u32,
    /// RCC_CFGR's bits but SW and SWS.
    cfgr: u32,
    /// The system clock in use, as SWS shows it.
    sws: u32,
}

impl Tree {
    const RESET: Tree = Tree { cr: CR_RESET & !HSIRDY, pllcfgr: PLLCFGR_RESET, cfgr: 0, sws: HSI };

    /// Whether the PLL runs, from the HSI, or else from the HSE.
    fn pll_from_hsi(self) -> Option<bool> {
        (self.cr & PLLON != 0).then_some(self.pllcfgr & PLLSRC == 0)
    }
}

pub struct Rcc {
    base: u32,
    names: Names,
    hsi: Hsi,
    tree: Tree,
    /// RCC_CFGR's SW: the system clock asked for.
    sw: u32,
    dckcfgr: u32,
    /// How often SYSCLK has changed.
    sysclk_changes: u32,
    /// MCO1 and MCO2, once `add` has made them.
    outputs: Vec<Output>,
    /// When PLLON was set, while it is.
    pll_since: Option<Time>,
    /// When the HSI is ready, while HSION is set.
    hsi_ready_at: Option<Time>,
    /// Until when HSIRDY stays set after HSION was last cleared.
    hsi_ready_until: Time,
    /// tLOCK, this chip's PLL lock time.
    pll_lock: Time,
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
    enabled_at: [Time; FLAGS],
    /// The time each clock was last ready at that set its flag, by bit, so
    /// that clearing the flag does not set it again.
    flagged: [Option<Time>; FLAGS],
    /// The cycle RCC waits for to set the next flag, if it waits.
    flag_wait: Option<u64>,
    /// RCC_BDCR but LSERDY.
    bdcr: u32,
    /// When the backup domain was last reset, and when RTCEN was last set.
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

/// Add the F4's RCC.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let mut rcc = Rcc::new(description, chip, cx);
    rcc.outputs = outputs::outputs(cx);
    let net = cx.signal(RTC_DOMAIN_RESET);
    rcc.rtc_reset = Some((cx.sim.driver_add(net, Electrical::PLACEHOLDER), false));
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
        let mut rcc = Rcc {
            base: description.base,
            names: Names::new(description),
            hsi: cx.hsi,
            tree: Tree::RESET,
            sw: HSI,
            dckcfgr: 0,
            sysclk_changes: 0,
            outputs: vec![],
            pll_since: None,
            hsi_ready_at: Some(Time::ZERO),
            hsi_ready_until: Time::ZERO,
            pll_lock: cx.time("tLOCK"),
            pll_ready_until: Time::ZERO,
            hse: None,
            bypass: None,
            lse: None,
            cier: 0,
            cifr: 0,
            enabled_at: [Time::ZERO; FLAGS],
            flagged: [None; FLAGS],
            flag_wait: None,
            bdcr: 0,
            rtc_reset_at: Time::ZERO,
            rtc_enabled_at: Time::ZERO,
            rtc_reset: None,
            lsi_since: None,
            csr: flags(Reset::PowerOn),
            enables,
            resets: PeripheralResets::with(chip, &peripheral_reset::F4),
            irq,
            waker: None,
        };
        rcc.reset_enables();
        let hz = rcc.hclk(rcc.tree).map(|rate| rate.nominal_hz);
        assert_eq!(hz, Ok(chip.reset_hz), "the chip starts at the reset clock");
        rcc
    }

    fn reset_enables(&mut self) {
        for enable in &mut self.enables {
            enable.value = enable.reset;
        }
    }

    /// The length of `count` HSI cycles.
    fn hsi_cycles(&self, count: u64) -> Time {
        Time::from_ps(count * 1_000_000_000_000 / self.hsi.rate.hz)
    }

    fn hse_hz(&self) -> u64 {
        self.hse.as_ref().map_or(0, Oscillator::hz)
    }

    /// The PLL's input as a fraction, with the HSE at `hse`.
    fn pll_input(&self, tree: Tree, hse: u64) -> (Rate, u64) {
        let rate = if tree.pllcfgr & PLLSRC == 0 { self.hsi.rate } else { hse.into() };
        (rate, u64::from(tree.pllcfgr & PLLM))
    }

    /// The PLL's output as a fraction.
    fn pll_output(&self, tree: Tree) -> (Rate, u64) {
        let (rate, divider) = self.pll_input(tree, self.hse_hz());
        (rate.derived(rate.nominal_hz * plln(tree.pllcfgr)), divider * pllp(tree.pllcfgr))
    }

    /// SYSCLK's rate as a fraction.
    fn sysclk(&self, tree: Tree) -> (Rate, u64) {
        match tree.sws {
            HSE => (self.hse_hz().into(), 1),
            PLL => self.pll_output(tree),
            _ => (self.hsi.rate, 1),
        }
    }

    /// HCLK's rate.
    fn hclk(&self, tree: Tree) -> Result<Rate, PeripheralFault> {
        let (rate, divider) = self.sysclk(tree);
        let divider = divider * hpre(tree.cfgr);
        if !rate.nominal_hz.is_multiple_of(divider) {
            return refused("an HCLK frequency that is not a whole number of hertz");
        }
        Ok(rate.derived(rate.nominal_hz / divider))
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
            PLLCFGR => self.tree.pllcfgr,
            CFGR => self.tree.cfgr | self.tree.sws << 2 | self.sw,
            CIR => self.cier << 8 | self.cifr,
            BDCR => self.bdcr | if self.lse_ready(now) { LSERDY } else { 0 },
            CSR => self.csr | self.ready(LSIRDYF, LSIRDY, now, shared),
            DCKCFGR => self.dckcfgr,
            _ => {
                let enable = self.enables.iter().find(|enable| enable.offset == offset);
                let sleeping = LOW_POWER_ENABLES.iter().find(|register| register.0 == offset);
                let value = enable.map(|enable| enable.value).or(self.resets.read(offset));
                let value = value.or(sleeping.map(|register| register.1));
                return value.ok_or_else(|| self.names.no_model(offset));
            }
        })
    }

    /// Take a new clock tree, or refuse it and change nothing.
    fn switch(&mut self, tree: Tree, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let rate = self.hclk(tree)?;
        // The limits are for the nominal frequency.
        let hz = rate.nominal_hz;
        let (pclk1, pclk2) = (ppre(tree.cfgr, PPRE1), ppre(tree.cfgr, PPRE2));
        if hz / pclk1 > PCLK1_MAX {
            return refused("a PCLK1 above 50 MHz (RM0383 rev 4 section 6.2)");
        }
        let scale = if tree.cr & PLLON != 0 { cx.shared::<Shared>().voltage_scale } else { 3 };
        if hz > scale_max(scale) {
            return refused(
                "an HCLK above what the regulator's voltage scale allows, 64 MHz in scale 3 or 84 \
                 MHz in scale 2 (PWR_CR VOS, RM0383 rev 4 section 5.4.1)",
            );
        }
        supply::follow(cx)?;
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        let changed = rate != clocks.rate();
        let old = (clocks.apb_divider(), clocks.apb2_divider());
        let set = |clocks: &mut crate::clocks::Clocks| {
            clocks.apb_divider_set(pclk1)?;
            clocks.apb2_divider_set(pclk2)?;
            if changed { clocks.hclk_set(rate) } else { Ok(()) }
        };
        if let Err(fault) = set(clocks) {
            clocks.apb_divider_set(old.0).expect("it was allowed a moment ago");
            clocks.apb2_divider_set(old.1).expect("it was allowed a moment ago");
            return Err(fault);
        }
        if (pclk1, pclk2) != old {
            cx.shared_mut::<Shared>().gates.pclk_changed();
        }
        // With the bypassed HSE as SYSCLK, HCLK has its edges.
        match self.hse_edges(tree) {
            Some(phase) if changed || tree.sws != self.tree.sws => {
                cx.clock_switch(cx.cycle + 1, rate, phase);
            }
            None if changed => cx.frequency_set(cx.cycle, rate),
            _ => {}
        }
        if self.sysclk(tree) != self.sysclk(self.tree) || tree.sws != self.tree.sws {
            self.sysclk_changes += 1;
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
    fn sw_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
    /// Section 6.3.4: each flag is "Set by hardware when" its clock "becomes
    /// stable and" its enable "is set". The HSI is ready before any enable can
    /// be set after a reset, so its flag waits for HSION.
    fn flags_update(&mut self, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut next: Option<Time> = None;
        for bit in 0..FLAGS {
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

    /// Take a new RCC_CR, section 6.3.1.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CR_BITS != 0 {
            return refused(RESERVED);
        }
        if value & CSSON != 0 {
            return refused("the clock security system (RCC_CR CSSON)");
        }
        if value & PLLI2SON != 0 {
            return refused("the PLL of the I2S clock (RCC_CR PLLI2SON)");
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
            _ => Some(self.hse_find(cr & HSEBYP != 0, now, cx)?),
        };
        if starts & PLLON != 0 {
            self.pll_check(tree, found.as_ref().map_or(self.hse_hz(), |(hse, _)| hse.hz()))?;
        }
        if let Some((hse, bypass)) = found {
            (self.hse, self.bypass) = (Some(hse), bypass);
        }
        self.switch(tree, cx)?;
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
            if self.hsi_ready(now) {
                // "After the HSION bit is cleared, HSIRDY goes low after 6 HSI
                // oscillator clock cycles."
                self.hsi_ready_until = now + self.hsi_cycles(6);
            }
            self.hsi_ready_at = None;
        }
        if starts & PLLON != 0 {
            self.pll_since = Some(now);
        } else if stops & PLLON != 0 {
            if pll_ready {
                self.pll_ready_until = now + self.hsi_cycles(PLL_STOP);
            }
            self.pll_since = None;
        }
        cx.shared_mut::<Shared>().pll_since = self.pll_since;
        self.sw_follow(cx)
    }

    /// Refuse a PLL that starts with `tree` outside its limits, the HSE at
    /// `hse` hertz.
    fn pll_check(&self, tree: Tree, hse: u64) -> Result<(), PeripheralFault> {
        let (Rate { nominal_hz: hz, .. }, pllm) = self.pll_input(tree, hse);
        let (plln, pllp) = (plln(tree.pllcfgr), pllp(tree.pllcfgr));
        let pllq = (tree.pllcfgr & PLLQ) >> PLLQ.trailing_zeros();
        if pllm < 2 || !(50..=432).contains(&plln) || pllq < 2 {
            return refused(
                "a wrong configuration of the PLL: PLLM is 2 to 63, PLLN 50 to 432 and PLLQ 2 to \
                 15 (RM0383 rev 4 section 6.3.2)",
            );
        }
        // Compared as fractions: hz / divider in the range.
        let within = |range: &RangeInclusive<u64>, hz: u64, divider: u64| {
            *range.start() * divider <= hz && hz <= *range.end() * divider
        };
        if !within(&PLL_IN, hz, pllm) {
            return refused("a PLL input outside 0.95 to 2.10 MHz (DS10314 rev 8 table 41)");
        }
        if !within(&VCO_OUT, hz * plln, pllm) {
            return refused("a PLL VCO output outside 100 to 432 MHz (DS10314 rev 8 table 41)");
        }
        if !within(&PLL_OUT, hz * plln, pllm * pllp) {
            return refused("a PLL output outside 24 to 100 MHz (DS10314 rev 8 table 41)");
        }
        Ok(())
    }

    /// The HSE, off, with its crystal, or with the clock on OSC_IN if it is
    /// bypassed, for setting HSEON at `now`.
    fn hse_find(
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
            // ES0287 rev 6 section 2.2.15: "When an external clock is used and
            // the HSE is bypassed, PH1 cannot be used as GPIO."
            let output = shared.hse_pins.as_ref();
            if output.is_some_and(|pins| cx.nets.driving(pins.nets.output).contains(&pins.chip)) {
                return refused(
                    "the HSE bypass while a GPIO port drives or pulls OSC_OUT (RCC_CR)",
                );
            }
            let hz = (&BYPASS_HZ, 1);
            let (clock, hse, finding) = bypass::find(pin, &shared.inputs, cx.nets, hz, now)?;
            finding.into_iter().for_each(|finding| cx.report(finding));
            return Ok((hse, Some(clock)));
        }
        let (hse, findings) = HSE_CRYSTAL.find(shared.hse_pins.as_ref(), cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok((hse, None))
    }

    /// Give the HSE its pins, or give them back to the ports. It has both while
    /// it is bypassed too, if the package has them.
    fn hse_pins_give(&self, to_oscillator: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        match self.bypass {
            Some(_) if shared.hse_pins.is_none() => shared.hse_input_give(to_oscillator),
            _ => shared.hse_pins_give(to_oscillator),
        }
    }

    /// Have the chip poll RCC when the clock of a bypassed HSE changes, while
    /// HSEON is set.
    fn hse_watch(&self, cx: &mut BusCx) {
        if let (true, Some(bypass), Some(waker)) =
            (self.tree.cr & HSEON != 0, self.bypass, &self.waker)
        {
            bypass.watch(2, waker, cx);
        }
    }

    /// Refuse a change of the clock of a bypassed HSE while HSEON is set.
    fn bypass_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        match self.bypass {
            Some(bypass) if self.tree.cr & HSEON != 0 => bypass.check(cx.nets),
            _ => Ok(()),
        }
    }

    /// Take a new RCC_PLLCFGR, section 6.3.2.
    fn pllcfgr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(PLLM | PLLN | PLLP | PLLSRC | PLLQ | PLLCFGR_BIT_29) != 0 {
            return refused(RESERVED);
        }
        if value != self.tree.pllcfgr && self.tree.cr & PLLON != 0 {
            return refused("a change of RCC_PLLCFGR while PLLON is set");
        }
        self.tree.pllcfgr = value;
        Ok(())
    }

    /// Take a new RCC_CFGR, section 6.3.3.
    fn cfgr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CFGR_KEPT | SW | SWS) != 0 {
            return refused(RESERVED);
        }
        outputs::check(value)?;
        let sw = value & SW;
        if sw == SW {
            return refused("SW = 11 in RCC_CFGR, which is not allowed");
        }
        let old = (self.sw, self.tree);
        self.switch(Tree { cfgr: value & CFGR_KEPT, ..self.tree }, cx)?;
        self.sw = sw;
        let result = self.sw_follow(cx);
        if result.is_err() {
            self.sw = old.0;
            self.switch(old.1, cx).expect("it was allowed before");
        }
        result
    }

    /// Take the bits `mask` covers of a write of `value` to RCC_CIR, section
    /// 6.3.4: its enables, and the clears of its flags. The flags are
    /// read-only.
    fn cir_write(&mut self, mask: u32, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CIR_BITS != 0 {
            return refused(RESERVED);
        }
        self.flags_update(cx);
        let cier = (self.cier << 8 & !mask | value & mask) >> 8 & READY_FLAGS;
        let now = cx.clock.time_of_edge(cx.cycle);
        for bit in (0..FLAGS).filter(|bit| (cier & !self.cier) >> bit & 1 != 0) {
            self.enabled_at[bit] = now;
        }
        self.cier = cier;
        self.cifr &= !(value >> 16 & READY_FLAGS);
        Ok(())
    }

    /// The LSE, off, with its crystal.
    fn lse_find(&self, cx: &mut BusCx) -> Result<Oscillator, PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let pins = cx.shared::<Shared>().lse_pins.as_ref();
        let (lse, findings) = LSE_CRYSTAL.find(pins, cx.nets, now)?;
        findings.into_iter().for_each(|finding| cx.report(finding));
        Ok(lse)
    }

    /// Take a new RCC_BDCR, section 6.3.17.
    fn bdcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !BDCR_BITS != 0 {
            return refused(RESERVED);
        }
        let value = value & !LSERDY;
        if !cx.shared::<Shared>().dbp {
            return Ok(());
        }
        if value & LSEBYP != 0 {
            return refused("the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if value & BDRST != 0 {
            if self.bdcr & LSEON != 0 || self.lse_ready(now) {
                return refused("a backup domain reset while the LSE runs or LSERDY is set");
            }
            if self.bdcr & BDRST == 0 {
                self.reset_rtc_domain(cx);
            }
            // Section 6.1.3: the reset sets "the RCC_BDCR register" to its
            // reset value, whatever the write has for the other bits.
            self.bdcr = BDRST;
            self.rtc_publish(cx);
            return Ok(());
        }
        let selected = self.bdcr & RTCSEL;
        if selected != 0 && value & RTCSEL != selected {
            return refused(
                "a change of RCC_BDCR's RTCSEL once set, which only a backup domain reset allows",
            );
        }
        if value & RTCSEL == RTCSEL {
            return refused("the HSE as the RTC clock (RCC_BDCR RTCSEL)");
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
                self.lse = Some(self.lse_find(cx)?);
            }
            if let Some(lse) = &mut self.lse {
                lse.request(Requester::Rcc, value & LSEON != 0, now);
            }
            let shared = cx.shared_mut::<Shared>();
            shared.lse.clone_from(&self.lse);
            shared.lse_pins_give(value & LSEON != 0);
        }
        if changed & value & RTCEN != 0 {
            self.rtc_enabled_at = now;
        }
        self.bdcr = value;
        self.rtc_publish(cx);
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

    /// Reset the backup domain, and wake the peripherals in it to see it.
    fn reset_rtc_domain(&mut self, cx: &mut BusCx) {
        self.rtc_reset_at = cx.clock.time_of_edge(cx.cycle);
        if let Some((driver, high)) = &mut self.rtc_reset {
            *high = !*high;
            cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
        }
    }

    /// The backup domain as RCC_BDCR sets it.
    fn rtc_domain(&self) -> RtcDomain {
        RtcDomain {
            source: Rcc::rtc_clock(self.bdcr),
            enabled: self.bdcr & RTCEN != 0,
            enabled_at: self.rtc_enabled_at,
            held: self.bdcr & BDRST != 0,
            reset_at: self.rtc_reset_at,
        }
    }

    /// Tell the peripherals the backup domain, and ask for the LSI while it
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

    /// Write the bits `mask` covers of RCC_CSR, section 6.3.18. RMVF clears the
    /// reset flags, and LSION switches the LSI. The flags and LSIRDY are
    /// read-only.
    fn csr_write(&mut self, mask: u32, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
        let mask = enable.gates.iter().fold(0, |mask, (bit, _)| mask | bit);
        if value & !mask != 0 {
            return refused("setting a reserved bit in an RCC clock enable register");
        }
        let gates = enable.gates.iter().map(|&(bit, gate)| (gate, value & bit != 0));
        gate::switch(&gates.collect::<Vec<_>>(), cx)?;
        enable.value = value;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        mask: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            CIR => return self.cir_write(mask, value, cx),
            CSR => return self.csr_write(mask, value, cx),
            _ => {}
        }
        // A narrow write keeps the other bytes as they read.
        let new = self.register(offset, cx)? & !mask | value;
        match offset {
            CR => self.cr_write(new, cx),
            CFGR => self.cfgr_write(new, cx),
            PLLCFGR => self.pllcfgr_write(new),
            BDCR => self.bdcr_write(new, cx),
            DCKCFGR if new & !TIMPRE != 0 => refused(RESERVED),
            DCKCFGR => {
                let multiple = if new & TIMPRE != 0 { 4 } else { 2 };
                let what = "changing RCC_DCKCFGR TIMPRE while a peripheral counts PCLK cycles";
                cx.shared_mut::<Shared>().clocks.timer_multiple_set(multiple, what)?;
                self.dckcfgr = new;
                Ok(())
            }
            AHB1RSTR | AHB2RSTR | APB1RSTR | APB2RSTR => self.resets.write(offset, new, cx),
            AHB1LPENR | AHB2LPENR | APB1LPENR | APB2LPENR => {
                if self.register(offset, cx)? != new {
                    return refused(
                        "a change of a peripheral's clock in Sleep mode (RCC_AHB1LPENR, \
                         RCC_AHB2LPENR, RCC_APB1LPENR or RCC_APB2LPENR)",
                    );
                }
                Ok(())
            }
            _ => self.write_enable(offset, new, cx),
        }
    }
}

/// RCC takes words, half-words and bytes (section 6.3).
impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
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
        if size == Size::Byte && offset & !3 == PLLCFGR && mask & PLLN != 0 {
            return refused(
                "a byte write to RCC_PLLCFGR's PLLN, which takes half-words and words (RM0383 rev \
                 4 section 6.3.2)",
            );
        }
        self.register_write(offset & !3, mask, value << shift & mask, cx)?;
        // The write may have started a clock whose flag RCC waits for.
        self.flags_update(cx);
        Ok(())
    }
}

/// The system clock switches when the clock SW asks for becomes ready.
impl Peripheral for Rcc {
    fn poll(&mut self, cx: &mut BusCx) {
        if let Err(fault) = self.bypass_check(cx).and_then(|()| self.sw_follow(cx)) {
            cx.fault(fault);
        }
        self.outputs_follow(cx);
        self.hse_watch(cx);
        self.flags_update(cx);
    }

    fn sleep(&mut self, mode: Option<u32>, _cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            Some(_) => {
                refused("Stop or Standby mode, whose clocks RCC of the STM32F4 does not model")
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

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// The registers go back to their reset values. The clock tree and the
    /// gates are shared, and the chip puts those back itself.
    ///
    /// Section 6.3.18: RCC_CSR is "reset by system reset, except reset flags by
    /// power reset only". Section 6.3.17: RCC_BDCR is "reset by Backup domain
    /// reset", which a power-on reset is too (section 6.1.3). Other resets keep
    /// it, and the LSI while the RTC asks for it. They keep RCC_CR's HSEBYP
    /// too, which section 6.3.1 does not say: an STM32F411RET6 does after NRST
    /// and after a software reset.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if matches!(cause, Reset::Standby | Reset::Shutdown) {
            return refused("a reset out of Standby mode, which RCC of the STM32F4 does not model");
        }
        if cause == Reset::PowerOn {
            self.bdcr = 0;
            self.csr = 0;
            self.rtc_reset_at = cx.clock.time_of_edge(cx.cycle);
            self.lsi_since = None;
            self.lse = None;
        } else {
            let shared = cx.shared_mut::<Shared>();
            shared.lse.clone_from(&self.lse);
            shared.lse_pins_give(self.bdcr & LSEON != 0);
            if let Some(started) = self.lsi_since {
                shared.lsi.resume(Requester::Rtc, started);
            }
        }
        cx.shared_mut::<Shared>().rtc = self.rtc_domain();
        self.csr = self.csr & RESET_FLAGS | flags(cause);
        (self.hse, self.bypass) = (None, None);
        let kept = if cause == Reset::PowerOn { 0 } else { self.tree.cr & HSEBYP };
        let tree = Tree { cr: Tree::RESET.cr | kept, ..Tree::RESET };
        (self.tree, self.sw, self.dckcfgr) = (tree, HSI, 0);
        (self.pll_since, self.hsi_ready_at, self.hsi_ready_until) =
            (None, Some(Time::ZERO), Time::ZERO);
        self.pll_ready_until = Time::ZERO;
        (self.cier, self.cifr) = (0, 0);
        // The chip has forgotten RCC's waits.
        (self.flagged, self.flag_wait) = ([None; FLAGS], None);
        self.outputs.iter_mut().for_each(|output| output.reset(cx));
        self.reset_enables();
        self.resets.reset();
        Ok(())
    }
}

mod outputs;

#[cfg(test)]
mod tests;
