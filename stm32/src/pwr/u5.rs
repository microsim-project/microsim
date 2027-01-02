//! The power controller of the STM32U5: RM0456 rev 7 chapter 10, with the
//! timing of DS14216 rev 5, the STM32U545's datasheet.
//!
//! PWR_VOSR's VOS selects the voltage range of the core's supply, which limits
//! HCLK and the clocks (sections 10.5.4 and 11.4.10): see
//! [`crate::clocks::Clocks::ruled_out`]. Range 4, the slowest, is the one after
//! a reset. A faster range counts once the voltage has risen, when VOSRDY and
//! ACTVOSRDY are set. A slower one counts at once, and is refused while HCLK or
//! a clock is too fast for it.
// TODO: measure on hardware when ACTVOS changes, and how long ACTVOSRDY stays
// clear as the voltage falls. The model has ACTVOS follow VOS at once, and
// ACTVOSRDY stay set as the voltage falls.
// TODO: measure on hardware how long the voltage takes from range 4 to range 2
// and from range 3 to range 1, which DS14216 rev 5 table 76 does not have. The
// model takes the time from range 4 to range 1, the longest.
//!
//! PWR_CR3's REGSEL selects the LDO or the SMPS, and PWR_SVMSR's REGS follows
//! once the regulator has changed. The two differ in how fast the voltage
//! rises.
//!
//! BOOSTEN switches the booster on, which has to be ready, as BOOSTRDY says,
//! before SYSCLK runs above 55 MHz, or else that is a finding. It works in
//! ranges 1 and 2, on the source of PLL1 divided by PLL1MBOOST to 4 to 16 MHz.
// TODO: measure on hardware how long the booster takes to start, which DS14216
// rev 5 does not say. The model takes the time from range 2 to range 1, from
// when both the voltage and that clock are there.
//!
//! USBBOOSTEN is the same for the OTG_HS: see [`usb`].
//!
//! DBP lifts the write protection of the backup domain: see [`Shared::dbp`]. It
//! does not protect PWR_BDCR1, against section 10.10.9 (ES0587 rev 6 section
//! 2.2.8). BREN there keeps the backup SRAM in Standby mode, and changes only
//! on the LDO. A backup domain reset clears it.
//! PWR_CR1's LPMS selects what deep sleep is: see [`stop`] and [`standby`].
//! ULPMEN, for the power that Standby mode takes, is kept. PWR_SR has
//! STOPF and SBF, which CSSF clears.
//!
//! PWR_CR2 switches the SRAMs off in Stop mode, and has the flash and SRAM4
//! wake faster: see [`stop`]. Its bits for the SRAMs of peripherals without a
//! model are kept.
//!
//! PWR_CR3's FSTEN has the regulators start faster as the chip wakes. Only a
//! power-on reset clears it (section 10.10.3), and with it Shutdown.
//!
//! PWR_SVMCR's ASV and USV lift the isolation of the parts on VDDA and VDDUSB
//! (sections 10.4.4 and 10.4.6). The signal [`ASV_SET`] tells the analog
//! peripherals, and [`USV_SET`] the USB. [`IO2SV_SET`] tells port G, whose pins
//! PG2 to PG15 are on VDDIO2 in a package with a pin for it (section 10.4.5).
//! In any other the bit is kept, and does nothing.
//!
//! PVDE switches on the programmable voltage detector, and UVMEN, AVM1EN and
//! AVM2EN the monitors of VDDUSB, which is on VDD's net, and of VDDA, and
//! IO2VMEN that of VDDIO2, on VDD's net too, in a package with a pin for it:
//! see [`monitor`].
//!
//! PWR_WUCR1 to PWR_WUCR3 select and enable the wake-up events, whose flags
//! PWR_WUSR has: see [`wake_up`]. While LPMS selects Stop 3 mode, a flag there
//! requests the interrupt PWR_S3WU (table 110).
//!
//! While PWR_APCR's APC is set, the pads have the pulls of PWR_PUCRx and
//! PWR_PDCRx beside those of GPIOx_PUPDR (section 10.10.20), with the pull-down
//! for a pad that is set in both. Opposite pulls from PWR and the port leave
//! the pin at an unknown level.
//!
//! What stands in front of this model has PWR_SECCFGR and PWR_PRIVCFGR, and
//! hides the bits that they and other peripherals make secure or privileged:
//! see `crate::trustzone::aware`.
//!
//! Not modelled, and a fault: the booster in ranges 3 and 4, a new range or
//! regulator while the last change goes on, switching off the power of an SRAM,
//! the monitor of VDDIO2, the SRAMs of the ICACHE, of DCACHE2 and of the DSI
//! switched off in Stop mode (ICRAMPDS, DC2RAMPDS and DSIRAMPDS), the
//! monitoring of the backup domain (MONEN) and charging VBAT (PWR_BDCR2),
//! reserved bits, accesses with the clock disabled in RCC, byte and half-word
//! accesses, of which section 10.10 says nothing, and the other registers.
// TODO: accesses to PWR_CR1, PWR_CR3, PWR_WUCR1 to PWR_WUCR3, PWR_BDCR1,
// PWR_BDCR2, PWR_WUSR, PWR_WUSCR, PWR_APCR and the pull registers take 14 AHB
// cycles more (sections 10.10.1, 10.10.3, 10.10.6 to 10.10.10 and 10.10.18 to
// 10.10.40). The model has
// none of them.

use std::cmp::Ordering;
use std::task::Waker;

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use self::monitor::Monitors;
use self::stop::STOP_2;
use self::wake_up::WakeUp;
use super::Standby;
use super::pulls::Pulls;
use crate::gate::Gate;
use crate::gpio::{IO2SV_SET, ON_VDDIO2};
use crate::u5::{Line, State};
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, gpio, ramcfg,
    reset,
};

pub mod monitor;
pub mod standby;
pub mod stop;
pub mod usb;
mod wake_up;

/// The offsets of the registers.
mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const CR3: u32 = 0x08;
    pub const VOSR: u32 = 0x0C;
    pub const SVMCR: u32 = 0x10;
    pub const WUCR1: u32 = 0x14;
    pub const WUCR2: u32 = 0x18;
    pub const WUCR3: u32 = 0x1C;
    pub const BDCR1: u32 = 0x20;
    pub const BDCR2: u32 = 0x24;
    pub const DBPR: u32 = 0x28;
    pub const UCPDR: u32 = 0x2C;
    pub const SECCFGR: u32 = 0x30;
    pub const PRIVCFGR: u32 = 0x34;
    pub const SR: u32 = 0x38;
    pub const SVMSR: u32 = 0x3C;
    pub const WUSR: u32 = 0x44;
    pub const WUSCR: u32 = 0x48;
    pub const APCR: u32 = 0x4C;
    /// The first of the pull registers, PWR_PUCRx and PWR_PDCRx of each port in
    /// turn, up to PWR_PDCRJ.
    pub const PUCRA: u32 = 0x50;
    pub const PDCRJ: u32 = 0x9C;
    pub const CR4: u32 = 0xA8;
}

// PWR_CR1, section 10.10.1.
const LPMS: u32 = 0b111;
const RRSB: u32 = 0b11 << 5;
const ULPMEN: u32 = 1 << 7;
/// On a chip with the OTG_HS.
const FORCE_USBPWR: u32 = 1 << 15;
/// SRAM1PD, SRAM2PD and SRAM4PD, and SRAM3PD on a chip with SRAM3.
const SRAM_PD: u32 = 0b1011 << 8;
const SRAM3PD: u32 = 1 << 10;
/// On a chip with SRAM5.
const SRAM5PD: u32 = 1 << 12;

// PWR_CR2, section 10.10.2.
/// SRAM1PDS1 to SRAM1PDS3, SRAM2PDS1, SRAM2PDS2 and SRAM4PDS.
const SRAM_PDS: u32 = 0b111_0111;
/// SRAM3PDS1 to SRAM3PDS8, on a chip with SRAM3.
const SRAM3_PDS: u32 = 0xFF << 16;
const ICRAMPDS: u32 = 1 << 8;
/// For the SRAMs of the LTDC and the GFXMMU.
const GPRAMPDS: u32 = 1 << 24;
/// DC2RAMPDS and DSIRAMPDS, for SRAMs without a model.
const GRAPHICS_PDS: u32 = 1 << 7 | 1 << 25;
/// For the SRAMs of the FMAC, the USB and the FDCAN.
const PRAMPDS: u32 = 1 << 11;
const DC1RAMPDS: u32 = 1 << 9;
const PKARAMPDS: u32 = 1 << 12;
const DMA2DRAMPDS: u32 = 1 << 10;
const SRAM4FWU: u32 = 1 << 13;
const FLASHFWU: u32 = 1 << 14;
const SRDRUN: u32 = 1 << 31;

// PWR_CR4, section 10.10.41, on a chip with SRAM5.
/// SRAM1PDS4 to SRAM1PDS12, SRAM3PDS9 to SRAM3PDS13 and SRAM5PDS1 to
/// SRAM5PDS13.
const LARGE_SRAM_PDS: u32 = 0x1FF | 0x1F << 10 | 0x1FFF << 16;

// PWR_CR3, section 10.10.3.
const REGSEL: u32 = 1 << 1;
const FSTEN: u32 = 1 << 2;

// PWR_VOSR, section 10.10.4.
const BOOSTRDY: u32 = 1 << 14;
const VOSRDY: u32 = 1 << 15;
const VOS: u32 = 0b11 << 16;
const BOOSTEN: u32 = 1 << 18;
// Those of the OTG_HS, on a chip that has it.
const USBBOOSTRDY: u32 = 1 << 13;
const USBPWREN: u32 = 1 << 19;
const USBBOOSTEN: u32 = 1 << 20;
const VDD11USBDIS: u32 = 1 << 21;

// PWR_SVMCR, section 10.10.5.
/// PVDE and PVDLS.
const PVD: u32 = 0b1111 << 4;
const PVDE: u32 = 1 << 4;
/// PVDO, in PWR_SVMSR.
const PVDO: u32 = 1 << 4;
/// The enable bits of the monitors. PWR_SVMSR has the ready flag of each at the
/// same place.
const UVMEN: u32 = 1 << 24;
const IO2VMEN: u32 = 1 << 25;
const AVM1EN: u32 = 1 << 26;
const AVM2EN: u32 = 1 << 27;
const USV: u32 = 1 << 28;
const IO2SV: u32 = 1 << 29;
const ASV: u32 = 1 << 30;
/// The signal that is high while ASV is set.
pub const ASV_SET: &str = "PWR_ASV";
/// The signal that is high while USV is set.
pub const USV_SET: &str = "PWR_USV";

// PWR_BDCR1, section 10.10.9.
const BREN: u32 = 1 << 0;
const MONEN: u32 = 1 << 4;

// PWR_BDCR2, section 10.10.10.
const VBE: u32 = 1 << 0;
const VBRS: u32 = 1 << 1;

// PWR_DBPR, section 10.10.11.
const DBP: u32 = 1 << 0;

// PWR_SR, section 10.10.15.
const CSSF: u32 = 1 << 0;
const STOPF: u32 = 1 << 1;
const SBF: u32 = 1 << 2;

// PWR_SVMSR, section 10.10.16.
const REGS: u32 = 1 << 1;
const ACTVOSRDY: u32 = 1 << 15;

// PWR_UCPDR, section 10.10.12. The pull-downs that UCPD_DBDIS disables are off
// already: the option PA15_PUPEN, which the model has as shipped, is "1: USB
// power delivery dead-battery disabled" (section 7.9.13), and the UCPD needs it
// "to guarantee the correct behavior of the Rd resistors" at 0 (section 74.4.6,
// which calls it USBPD_DIS). Section 10.10.12 has them enabled "After exiting
// reset", and names no option.
const UCPD_DBDIS: u32 = 1 << 0;
const UCPD_STBY: u32 = 1 << 1;

// PWR_APCR, section 10.10.20.
const APC: u32 = 1 << 0;

/// The bits of PWR_PUCRx and PWR_PDCRx that are reserved for pads of port
/// `port`: sections 10.10.21, 10.10.22 and 10.10.24. The pads are those of the
/// debug port, which take their pull of the reset alone (section 10.7.9).
fn pulls_reserved(port: char) -> [u32; 2] {
    match port {
        'A' => [1 << 14, 1 << 13 | 1 << 15],
        'B' => [0, 1 << 4],
        _ => [0, 0],
    }
}

/// The registers the model implements, with the reset values of RM0456 rev 7
/// section 10.10.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "VOSR", offset: reg::VOSR, reset: Some(VOSRDY) },
    ModelledRegister { name: "SVMCR", offset: reg::SVMCR, reset: Some(0) },
    ModelledRegister { name: "BDCR1", offset: reg::BDCR1, reset: Some(0) },
    ModelledRegister { name: "BDCR2", offset: reg::BDCR2, reset: Some(0) },
    ModelledRegister { name: "DBPR", offset: reg::DBPR, reset: Some(0) },
    ModelledRegister { name: "SECCFGR", offset: reg::SECCFGR, reset: Some(0) },
    ModelledRegister { name: "PRIVCFGR", offset: reg::PRIVCFGR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "SVMSR", offset: reg::SVMSR, reset: Some(ACTVOSRDY) },
    ModelledRegister { name: "WUCR1", offset: reg::WUCR1, reset: Some(0) },
    ModelledRegister { name: "WUCR2", offset: reg::WUCR2, reset: Some(0) },
    ModelledRegister { name: "WUCR3", offset: reg::WUCR3, reset: Some(0) },
    ModelledRegister { name: "WUSR", offset: reg::WUSR, reset: Some(0) },
    ModelledRegister { name: "WUSCR", offset: reg::WUSCR, reset: Some(0) },
    ModelledRegister { name: "APCR", offset: reg::APCR, reset: Some(0) },
    ModelledRegister { name: "PUCRA", offset: reg::PUCRA, reset: Some(0) },
    ModelledRegister { name: "PDCRA", offset: reg::PUCRA + 0x04, reset: Some(0) },
    ModelledRegister { name: "PUCRB", offset: reg::PUCRA + 0x08, reset: Some(0) },
    ModelledRegister { name: "PDCRB", offset: reg::PUCRA + 0x0c, reset: Some(0) },
    ModelledRegister { name: "PUCRC", offset: reg::PUCRA + 0x10, reset: Some(0) },
    ModelledRegister { name: "PDCRC", offset: reg::PUCRA + 0x14, reset: Some(0) },
    ModelledRegister { name: "PUCRD", offset: reg::PUCRA + 0x18, reset: Some(0) },
    ModelledRegister { name: "PDCRD", offset: reg::PUCRA + 0x1c, reset: Some(0) },
    ModelledRegister { name: "PUCRE", offset: reg::PUCRA + 0x20, reset: Some(0) },
    ModelledRegister { name: "PDCRE", offset: reg::PUCRA + 0x24, reset: Some(0) },
    ModelledRegister { name: "PUCRG", offset: reg::PUCRA + 0x30, reset: Some(0) },
    ModelledRegister { name: "PDCRG", offset: reg::PUCRA + 0x34, reset: Some(0) },
    ModelledRegister { name: "PUCRH", offset: reg::PUCRA + 0x38, reset: Some(0) },
    ModelledRegister { name: "PDCRH", offset: reg::PUCRA + 0x3c, reset: Some(0) },
];

/// Those of UCPD1, of the ports and of the larger SRAMs, which only some chips
/// have.
pub const EXTRA_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "UCPDR", offset: reg::UCPDR, reset: Some(0) },
    ModelledRegister { name: "PUCRF", offset: reg::PUCRA + 0x28, reset: Some(0) },
    ModelledRegister { name: "PDCRF", offset: reg::PUCRA + 0x2c, reset: Some(0) },
    ModelledRegister { name: "PUCRI", offset: reg::PUCRA + 0x40, reset: Some(0) },
    ModelledRegister { name: "PDCRI", offset: reg::PUCRA + 0x44, reset: Some(0) },
    ModelledRegister { name: "PUCRJ", offset: reg::PUCRA + 0x48, reset: Some(0) },
    ModelledRegister { name: "PDCRJ", offset: reg::PDCRJ, reset: Some(0) },
    ModelledRegister { name: "CR4", offset: reg::CR4, reset: Some(0) },
];

/// The boosters of the core's supply, as PWR and RCC share them: that for a
/// fast SYSCLK, and on a chip with the OTG_HS that of its PHY. They have one
/// clock.
#[derive(Clone, Copy, Debug, Default)]
pub struct Booster {
    /// The nominal frequency of the clock that RCC gives them, and when that
    /// is, or was, ready, if they have one.
    pub clock: Option<(u64, Time)>,
    /// SYSCLK's nominal frequency, once RCC has changed it.
    pub sysclk_hz: u64,
    /// BOOSTEN's.
    system: Switch,
    /// USBBOOSTEN's.
    usb: Switch,
}

/// The switch of a booster.
#[derive(Clone, Copy, Debug, Default)]
struct Switch {
    /// From when the booster may start, while it is on.
    on_at: Option<Time>,
    /// How long it takes to start.
    start_up: Time,
}

impl Booster {
    /// Whether BOOSTEN or USBBOOSTEN is set.
    pub fn is_on(&self) -> bool {
        self.system.on_at.or(self.usb.on_at).is_some()
    }

    /// Whether USBBOOSTRDY is set.
    fn is_usb_ready(&self, now: Time) -> bool {
        self.is_ready(self.usb, now)
    }

    /// Whether the booster of `switch` is ready. It needs its clock, which it
    /// loses with an HSE that fails. It starts once it has one, as ST's HAL
    /// sets BOOSTEN before it selects PLL1's source.
    // TODO: measure on hardware whether BOOSTRDY drops as the clock stops.
    fn is_ready(&self, switch: Switch, now: Time) -> bool {
        let starts = switch.on_at.zip(self.clock).map(|(on, (_, clock))| on.max(clock));
        starts.is_some_and(|at| now >= at + switch.start_up)
    }

    /// The booster bits of PWR_VOSR at `now`.
    fn flags(&self, now: Time) -> u32 {
        flag(BOOSTEN, self.system.on_at.is_some())
            | flag(BOOSTRDY, self.is_ready(self.system, now))
            | flag(USBBOOSTEN, self.usb.on_at.is_some())
            | flag(USBBOOSTRDY, self.is_usb_ready(now))
    }

    /// Switch both off, as every Stop mode does.
    fn stop(&mut self) {
        (self.system.on_at, self.usb.on_at) = (None, None);
    }
}

impl Switch {
    /// Be on from `at`, if it is not yet, or off.
    fn follow(&mut self, is_on: bool, at: Time, start_up: Time) {
        if !is_on {
            self.on_at = None;
        } else if self.on_at.is_none() {
            *self = Switch { on_at: Some(at), start_up };
        }
    }
}

/// Report SYSCLK running at `sysclk_hz`, above 55 MHz, without the booster, if
/// it does.
///
/// Section 10.10.4: SYSCLK "can be switched higher than 55 MHz only after"
/// BOOSTRDY is set. Most of ST's examples for the low-layer drivers leave the
/// booster off at 160 MHz, so that is a finding and not a fault.
pub fn booster_check(sysclk_hz: u64, cx: &mut BusCx) {
    let now = cx.clock.time_of_edge(cx.cycle);
    let booster = cx.shared::<Shared>().u5.booster;
    if sysclk_hz > BOOST_FROM_HZ && !booster.is_ready(booster.system, now) {
        cx.report(Finding {
            kind: FindingKind::SpeedGrade,
            net: None,
            time: now,
            by: "SYSCLK above 55 MHz without the booster ready (PWR_VOSR BOOSTEN and BOOSTRDY)",
            component: (),
        });
    }
}

/// The highest SYSCLK that needs no booster.
const BOOST_FROM_HZ: u64 = 55_000_000;

/// How long a regulator, the LDO or the SMPS, takes to change something, from
/// DS14216 rev 5 table 76.
#[derive(Clone, Copy, Debug)]
struct Regulator {
    /// From the other regulator to this one, in each range from range 1.
    start: [Time; 4],
    /// To each of the ranges 1 to 3 from the one below it.
    step: [Time; 3],
    /// From range 4 to range 1.
    full: Time,
}

impl Regulator {
    fn ldo(cx: &Context) -> Regulator {
        Regulator {
            start: ["tLDO(1)", "tLDO(2)", "tLDO(3)", "tLDO(4)"].map(|symbol| cx.time(symbol)),
            step: ["tVOST(LDO,2,1)", "tVOST(LDO,3,2)", "tVOST(LDO,4,3)"]
                .map(|symbol| cx.time(symbol)),
            full: cx.time("tVOST(LDO,4,1)"),
        }
    }

    fn smps(cx: &Context) -> Regulator {
        Regulator {
            start: ["tSMPS(1)", "tSMPS(2)", "tSMPS(3)", "tSMPS(4)"].map(|symbol| cx.time(symbol)),
            step: ["tVOST(SMPS,2,1)", "tVOST(SMPS,3,2)", "tVOST(SMPS,4,3)"]
                .map(|symbol| cx.time(symbol)),
            full: cx.time("tVOST(SMPS,4,1)"),
        }
    }

    /// How long the voltage takes to rise from range `from` to range `to`.
    fn rise(self, from: usize, to: usize) -> Time {
        if from == to + 1 { self.step[to - 1] } else { self.full }
    }
}

/// The power controller of the STM32U5.
pub struct Pwr {
    base: u32,
    names: Names,
    gate: Gate,
    /// The LDO and the SMPS.
    regulators: [Regulator; 2],
    cr1: u32,
    cr2: u32,
    cr4: u32,
    svmcr: u32,
    monitors: Monitors,
    vos: u32,
    /// REGSEL: the SMPS is selected.
    smps: bool,
    /// When the regulator is, or was, the one selected.
    regulator_at: Time,
    fsten: bool,
    /// PWR_SR's STOPF and SBF.
    stopf: bool,
    sbf: bool,
    wake_up: WakeUp,
    /// PWR_APCR's APC.
    apc: bool,
    /// PWR_PUCRx and PWR_PDCRx.
    pulls: Pulls,
    /// The wake-up times of the Stop modes, by regulator.
    wake_up_times: [[stop::WakeUpTimes; 4]; 2],
    standby_times: standby::WakeUpTimes,
    srams: Vec<standby::Sram>,
    /// The bits of PWR_CR2 that switch off SRAMs of the chip in Stop mode.
    srams_off: u32,
    has_sram5: bool,
    /// The address and the size of the backup SRAM.
    backup_sram: Option<(u32, u32)>,
    /// PWR_UCPDR's UCPD_DBDIS, and whether the chip has UCPD1.
    ucpd_dbdis: bool,
    has_ucpd: bool,
    /// The drivers of PA11 and PA12, on a chip with the OTG_HS.
    usb_pads: Option<[DriverId; 2]>,
    /// PWR_BDCR1's BREN.
    bren: bool,
    /// When the backup domain was reset, as last seen.
    backup_reset_at: Time,
    /// Where the chip stands with Standby or Shutdown, and which it is.
    standby: Standby,
    shutdown: bool,
    /// PWR requests the interrupt PWR_S3WU.
    requests: bool,
    may_lock_up: bool,
    has_pka: bool,
    has_dma2d: bool,
    /// The chip is an STM32U599 or STM32U5A9.
    has_graphics: bool,
    /// The driver of [`gpio::PINS_OFF`].
    pins_off: DriverId,
    /// Whether the package has the SMPS, and a pin for VDDIO2.
    has_smps: bool,
    has_vddio2: bool,
    /// The drivers of [`ASV_SET`], [`USV_SET`] and [`IO2SV_SET`], with the bit
    /// of each.
    valid: [(DriverId, u32); 3],
    /// The driver of [`reset::WOKEN`], and whether it is high.
    woken: (DriverId, bool),
    /// The gates of the peripherals that may ask for their clocks in Stop mode.
    autonomous: Vec<Gate>,
    /// The bus clocks of the DMAs.
    bus_clocks: Vec<stop::BusClock>,
    /// The chip is in Stop mode, and does not wake from it yet.
    is_stopped: bool,
    /// The last cycle without HCLK, while the chip wakes from Stop mode.
    starts: Option<u64>,
    waker: Option<Waker>,
}

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let pins_off = cx.signal(gpio::PINS_OFF);
    let pins_off = cx.sim.driver_add(pins_off, Electrical::PLACEHOLDER);
    let valid = [(ASV_SET, ASV), (USV_SET, USV), (IO2SV_SET, IO2SV)].map(|(signal, bit)| {
        let net = cx.signal(signal);
        (cx.sim.driver_add(net, Electrical::PLACEHOLDER), bit)
    });
    let has_pin = |name: &str| chip.supplies.iter().any(|pin| pin.name == name);
    let woken = cx.signal(reset::WOKEN);
    let woken = cx.sim.driver_add(woken, Electrical::PLACEHOLDER);
    let pwr = Pwr {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        regulators: [Regulator::ldo(cx), Regulator::smps(cx)],
        cr1: 0,
        cr2: 0,
        cr4: 0,
        svmcr: 0,
        monitors: Monitors::new(chip, cx),
        vos: 0,
        smps: false,
        regulator_at: Time::ZERO,
        fsten: false,
        stopf: false,
        sbf: false,
        wake_up: WakeUp::new(chip, cx),
        apc: false,
        pulls: Pulls::new('J', pulls_reserved, chip, cx),
        wake_up_times: stop::WakeUpTimes::new(cx),
        standby_times: standby::WakeUpTimes::new(cx),
        srams: standby::srams(chip),
        srams_off: SRAM_PDS | if chip.sram3.is_some() { SRAM3_PDS } else { 0 },
        has_sram5: chip.sram5.is_some(),
        backup_sram: chip.backup_sram,
        bren: false,
        backup_reset_at: Time::ZERO,
        standby: Standby::No,
        shutdown: false,
        requests: false,
        may_lock_up: cx.is_revision_of(Line::U545, &["Z"])
            || cx.is_revision_of(Line::U585, &["W"])
            || cx.is_revision_of(Line::U595, &["X"]),
        has_ucpd: chip.peripheral("UCPD1").is_some(),
        ucpd_dbdis: false,
        usb_pads: chip.peripheral("OTG_HS").map(|_| usb::pads_add(cx)),
        has_pka: chip.peripheral("PKA").is_some(),
        has_dma2d: chip.peripheral("DMA2D").is_some(),
        has_graphics: chip.peripheral("GFXMMU").is_some(),
        pins_off,
        has_smps: has_pin("VDDSMPS"),
        has_vddio2: has_pin("VDDIO2"),
        valid,
        woken: (woken, false),
        autonomous: stop::autonomous(chip, cx),
        bus_clocks: stop::BusClock::all(chip, cx),
        is_stopped: false,
        starts: None,
        waker: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, pwr);
}

/// PWR refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// `bit`, if it is `set`.
fn flag(bit: u32, set: bool) -> u32 {
    if set { bit } else { 0 }
}

/// The voltage range that VOS in `vosr` selects.
fn range(vosr: u32) -> usize {
    4 - ((vosr & VOS) >> 16) as usize
}

/// Whether a booster may be on in voltage range `range`.
///
/// Section 10.5.4: PLL1's source is divided to 4 to 16 MHz.
fn boosten_check(booster: &Booster, range: usize) -> Result<(), PeripheralFault> {
    if range > 2 {
        return refused("the booster in voltage range 3 or 4 (PWR_VOSR BOOSTEN and USBBOOSTEN)");
    }
    match booster.clock {
        None | Some((4_000_000..=16_000_000, _)) => Ok(()),
        Some(_) => refused(
            "a booster clock outside 4 to 16 MHz (RCC_PLL1CFGR PLL1MBOOST, RM0456 rev 7 section \
             10.5.4)",
        ),
    }
}

impl Pwr {
    /// The offset of the register an access at `addr` reaches, if PWR takes
    /// it.
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("PWR with its clock disabled in RCC_AHB3ENR");
        }
        let offset = addr - self.base;
        let modelled = match offset & !3 {
            offset @ reg::PUCRA..=reg::PDCRJ => self.pulls.bits(offset - reg::PUCRA).is_some(),
            reg::UCPDR => self.has_ucpd,
            reg::CR4 => self.has_sram5,
            offset => REGISTERS.iter().any(|register| register.offset == offset),
        };
        if !modelled {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("a byte or half-word access to PWR, of which RM0456 says nothing");
        }
        Ok(offset)
    }

    /// Have the chip poll PWR when a wake-up event may come.
    fn wake_up_watch(&self, cx: &mut BusCx) {
        if let Some(waker) = &self.waker {
            self.wake_up.watch(waker, cx);
            self.monitors.watch(waker, cx);
        }
    }

    /// Have the monitors follow their supplies, but in Stop 3.
    fn monitors_follow(&mut self, cx: &mut BusCx) {
        if self.is_stopped && self.cr1 & LPMS == stop::STOP_3 {
            return;
        }
        if let Err(fault) = self.monitors.follow(self.svmcr, cx) {
            cx.fault(fault);
        }
    }

    /// Whether the regulator still changes at `now`.
    fn changes_regulator(&self, now: Time) -> bool {
        now < self.regulator_at
    }

    /// Whether the voltage or the regulator still changes.
    fn is_changing(&self, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        clocks.settle(now)?;
        Ok(clocks.is_rising() || self.changes_regulator(now))
    }

    /// Whether a peripheral is at work that may ask for its clock in Stop mode
    /// and is not set up to work there.
    fn is_autonomous_at_work(&self, cx: &BusCx) -> bool {
        let gates = &cx.shared::<Shared>().gates;
        self.autonomous.iter().any(|&gate| gates.is_held(gate) && !gates.in_stop(gate).works)
    }

    /// Clear the registers that Standby keeps, but for PWR_CR3's FSTEN and
    /// PWR_SR's SBF.
    fn kept_clear(&mut self, cx: &mut BusCx) {
        self.cr1 = 0;
        self.smps = false;
        self.ucpd_dbdis = false;
        self.wake_up.clear();
        self.apc = false;
        self.pulls.clear();
        self.pulls.apply(false, cx);
    }

    /// Take a new PWR_CR1, section 10.10.1.
    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let has_sram3 = self.srams_off & SRAM3_PDS != 0;
        if value & SRAM_PD != 0
            || has_sram3 && value & SRAM3PD != 0
            || self.has_sram5 && value & SRAM5PD != 0
        {
            return refused("switching off the power of an SRAM (PWR_CR1 SRAM1PD to SRAM5PD)");
        }
        let usb = if self.usb_pads.is_some() { FORCE_USBPWR } else { 0 };
        if value & !(LPMS | RRSB | ULPMEN | usb) != 0 {
            return refused("setting a reserved bit of PWR_CR1");
        }
        self.cr1 = value;
        let shared = cx.shared_mut::<Shared>();
        (shared.standby, shared.lpms) = (standby::mode(value, self.bren), value & LPMS);
        self.stop_3_publish(cx);
        Ok(())
    }

    /// Clear BREN if the backup domain was reset since the last look: "A backup
    /// domain reset affects" PWR_BDCR1 (section 11.3.3).
    fn bren_follow(&mut self, cx: &BusCx) {
        let domain = &cx.shared::<Shared>().rtc;
        let (held, reset_at) = (domain.held, domain.reset_at);
        let seen = std::mem::replace(&mut self.backup_reset_at, reset_at);
        if held || seen != reset_at {
            self.bren = false;
        }
    }

    /// Take a new BREN in PWR_BDCR1, section 10.10.9.
    fn bren_write(&mut self, bren: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if bren != self.bren && self.smps {
            return refused(
                "a change of PWR_BDCR1's BREN on the SMPS, which takes one on \
                 the LDO only (RM0456 rev 7 section 10.10.9)",
            );
        }
        if bren && cx.shared::<Shared>().rtc.held {
            return refused("setting PWR_BDCR1's BREN while RCC_BDCR's BDRST holds it in reset");
        }
        self.bren = bren;
        cx.shared_mut::<Shared>().standby = standby::mode(self.cr1, bren);
        Ok(())
    }

    /// Take a new PWR_CR2, section 10.10.2.
    fn cr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & PKARAMPDS != 0 && !self.has_pka {
            return refused("PWR_CR2's PKARAMPDS on a chip without the PKA");
        }
        if value & ICRAMPDS != 0 {
            return refused("the ICACHE's SRAM switched off in Stop mode (PWR_CR2 ICRAMPDS)");
        }
        if value & GRAPHICS_PDS != 0 && self.has_graphics {
            return refused(
                "an SRAM of DCACHE2 or the DSI switched off in Stop mode (PWR_CR2 DC2RAMPDS or \
                 DSIRAMPDS)",
            );
        }
        let dma2d = if self.has_dma2d { DMA2DRAMPDS } else { 0 };
        let graphics = if self.has_graphics { GPRAMPDS } else { 0 };
        let others =
            PRAMPDS | DC1RAMPDS | PKARAMPDS | SRAM4FWU | FLASHFWU | SRDRUN | dma2d | graphics;
        if value & !(self.srams_off | others) != 0 {
            return refused("setting a reserved bit of PWR_CR2");
        }
        self.cr2 = value;
        Ok(())
    }

    /// Take a new PWR_CR4, section 10.10.41.
    fn cr4_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !LARGE_SRAM_PDS != 0 {
            return refused("setting a reserved bit of PWR_CR4");
        }
        self.cr4 = value;
        Ok(())
    }

    /// The bits of PWR_CR2, and above them those of PWR_CR4.
    fn powers_off(&self) -> u64 {
        u64::from(self.cr2) | u64::from(self.cr4) << 32
    }

    /// Take a new PWR_SVMCR, section 10.10.5.
    fn svmcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & IO2VMEN != 0 && !self.has_vddio2 {
            return refused("the monitor of VDDIO2 on a package without its pin (IO2VMEN)");
        }
        if value & !(PVD | UVMEN | IO2VMEN | AVM1EN | AVM2EN | ASV | IO2SV | USV) != 0 {
            return refused("setting a reserved bit of PWR_SVMCR");
        }
        self.svmcr = self.monitors.locked(self.svmcr, value, cx);
        self.monitors.follow(self.svmcr, cx)?;
        for (driver, bit) in self.valid {
            cx.drive(driver, if value & bit != 0 { Drive::High } else { Drive::Low });
        }
        cx.shared_mut::<Shared>().u5.usb_supply.usv = value & USV != 0;
        self.pulls_apply(cx)
    }

    /// Pull the pads as the registers say. Those on VDDIO2 have to have it.
    fn pulls_apply(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is_isolated = self.has_vddio2 && self.svmcr & IO2SV == 0;
        if self.apc && is_isolated && self.pulls.on('G') & u32::from(ON_VDDIO2) != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a pull of PWR on PG2 to PG15 with VDDIO2 isolated (IO2SV in PWR_SVMCR \
                       clear)",
            });
        }
        self.pulls.apply(self.apc, cx);
        Ok(())
    }

    /// Take a new PWR_CR3, section 10.10.3.
    fn cr3_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(REGSEL | FSTEN) != 0 {
            return refused("setting a reserved bit of PWR_CR3");
        }
        let smps = value & REGSEL != 0;
        if smps && !self.has_smps {
            return refused("the SMPS on a package without it (PWR_CR3 REGSEL)");
        }
        if smps == self.smps {
            self.fsten = value & FSTEN != 0;
            return Ok(());
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if self.changes_regulator(now) || cx.shared::<Shared>().clocks.is_rising() {
            return refused("another regulator while the voltage or the regulator still changes");
        }
        (self.smps, self.fsten) = (smps, value & FSTEN != 0);
        self.regulator_at = now + self.regulators[usize::from(smps)].start[range(self.vos) - 1];
        Ok(())
    }

    /// Take a new PWR_VOSR, section 10.10.4, whose ready flags are read-only.
    fn vosr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let usb = match self.usb_pads {
            Some(_) => USBPWREN | USBBOOSTEN | USBBOOSTRDY | VDD11USBDIS,
            None => 0,
        };
        if value & !(VOS | VOSRDY | BOOSTRDY | BOOSTEN | usb) != 0 {
            return refused("setting a reserved bit of PWR_VOSR");
        }
        let (old, new) = (range(self.vos), range(value));
        let now = cx.clock.time_of_edge(cx.cycle);
        let regulator = self.regulators[usize::from(self.smps)];
        let changes_regulator = self.changes_regulator(now);
        let Shared { clocks, u5: State { booster, usb_supply, .. }, .. } =
            cx.shared_mut::<Shared>();
        if new != old && (clocks.is_rising() || changes_regulator) {
            return refused(
                "another voltage range while the voltage or the regulator still changes",
            );
        }
        let (boosts, boosts_usb) = (value & BOOSTEN != 0, value & USBBOOSTEN != 0);
        if boosts || boosts_usb {
            boosten_check(booster, new)?;
        }
        match new.cmp(&old) {
            Ordering::Greater => clocks.range_set(new)?,
            Ordering::Less => clocks.range_raise(new, now + regulator.rise(old, new)),
            Ordering::Equal => {}
        }
        let was_on = booster.system.on_at.is_some();
        let (at, start_up) = (clocks.rises_until().unwrap_or(now), regulator.step[0]);
        booster.system.follow(boosts, at, start_up);
        booster.usb.follow(boosts_usb, at, start_up);
        usb_supply.bits = value & (USBPWREN | VDD11USBDIS);
        let sysclk_hz = booster.sysclk_hz;
        self.vos = value & VOS;
        ramcfg::check(cx);
        if was_on && !boosts {
            booster_check(sysclk_hz, cx);
        }
        Ok(())
    }
}

/// The registers take word accesses.
// TODO: measure on hardware whether they take others.
impl MemoryMapped for Pwr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        self.bren_follow(cx);
        self.wake_up.read(cx);
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.settle(now)?;
        let ready = !shared.clocks.is_rising();
        let (booster, usb) = (shared.u5.booster, shared.u5.usb_supply);
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::CR4 => self.cr4,
            reg::CR3 => flag(REGSEL, self.smps) | flag(FSTEN, self.fsten),
            reg::SVMCR => self.svmcr,
            reg::VOSR => self.vos | flag(VOSRDY, ready) | booster.flags(now) | usb.bits,
            reg::BDCR1 => flag(BREN, self.bren),
            reg::DBPR => flag(DBP, shared.dbp),
            reg::SVMSR => {
                let smps = self.smps != self.changes_regulator(now);
                self.monitors.follow(self.svmcr, cx)?;
                let flags = self.monitors.flags();
                self.vos | flag(ACTVOSRDY, ready) | flag(REGS, smps) | flags
            }
            reg::SR => flag(STOPF, self.stopf) | flag(SBF, self.sbf),
            reg::WUCR1 => self.wake_up.enabled,
            reg::WUCR2 => self.wake_up.low,
            reg::WUCR3 => self.wake_up.selected,
            reg::WUSR => self.wake_up.status(cx),
            reg::UCPDR => flag(UCPD_DBDIS, self.ucpd_dbdis),
            reg::APCR => flag(APC, self.apc),
            reg::PUCRA..=reg::PDCRJ => self.pulls.value(offset - reg::PUCRA),
            // PWR_BDCR2, PWR_SECCFGR and PWR_PRIVCFGR, and
            // PWR_WUSCR.
            _ => 0,
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        self.bren_follow(cx);
        self.wake_up.read(cx);
        let now = cx.clock.time_of_edge(cx.cycle);
        cx.shared_mut::<Shared>().clocks.settle(now)?;
        match offset {
            reg::CR1 => self.cr1_write(value, cx),
            reg::CR2 => self.cr2_write(value),
            reg::CR4 => self.cr4_write(value),
            reg::CR3 => self.cr3_write(value, cx),
            reg::SVMCR => self.svmcr_write(value, cx),
            reg::VOSR => self.vosr_write(value, cx),
            reg::BDCR1 if value & MONEN != 0 => {
                refused("the monitoring of the backup domain (PWR_BDCR1 MONEN)")
            }
            reg::BDCR1 if value & !BREN != 0 => refused("setting a reserved bit of PWR_BDCR1"),
            reg::BDCR1 => self.bren_write(value & BREN != 0, cx),
            reg::BDCR2 if value & (VBE | VBRS) != 0 => {
                refused("charging the battery on VBAT (PWR_BDCR2 VBE and VBRS)")
            }
            reg::BDCR2 if value != 0 => refused("setting a reserved bit of PWR_BDCR2"),
            reg::DBPR if value & !DBP != 0 => refused("setting a reserved bit of PWR_DBPR"),
            reg::DBPR => {
                cx.shared_mut::<Shared>().dbp = value & DBP != 0;
                Ok(())
            }
            reg::SR if value & !(CSSF | STOPF | SBF) != 0 => {
                refused("setting a reserved bit of PWR_SR")
            }
            reg::SR => {
                if value & CSSF != 0 {
                    (self.stopf, self.sbf) = (false, false);
                }
                Ok(())
            }
            reg::UCPDR if value & UCPD_STBY != 0 => refused(
                "keeping the setup of UCPD1 in Stop 3 and Standby mode (PWR_UCPDR UCPD_STBY)",
            ),
            reg::UCPDR if value & !UCPD_DBDIS != 0 => {
                refused("setting a reserved bit of PWR_UCPDR")
            }
            reg::UCPDR => {
                self.ucpd_dbdis = value & UCPD_DBDIS != 0;
                Ok(())
            }
            reg::WUCR1 => {
                self.wake_up.enabled_write(value, cx)?;
                self.wake_up_watch(cx);
                self.stop_3_publish(cx);
                Ok(())
            }
            reg::WUCR2 => self.wake_up.low_write(value),
            reg::WUCR3 => self.wake_up.selected_write(value),
            reg::WUSCR => self.wake_up.flags_clear(value),
            reg::APCR if value & !APC != 0 => refused("setting a reserved bit of PWR_APCR"),
            reg::APCR => {
                self.apc = value & APC != 0;
                self.pulls_apply(cx)
            }
            reg::PUCRA..=reg::PDCRJ => {
                let register = offset - reg::PUCRA;
                if self.pulls.bits(register).is_none_or(|bits| value & !bits != 0) {
                    return refused("setting a reserved bit of PWR_PUCRx or PWR_PDCRx");
                }
                self.pulls.value_set(register, value);
                self.pulls_apply(cx)
            }
            // Read-only, or secure code's.
            _ => Ok(()),
        }
    }
}

/// The voltage and the regulator have changed by the time someone looks.
impl Peripheral for Pwr {
    fn poll(&mut self, cx: &mut BusCx) {
        self.wake_up.read(cx);
        self.requests_update(cx);
        self.monitors_follow(cx);
        self.wake_up_watch(cx);
        self.standby_follow(cx);
        self.stop_follow(cx);
        self.bus_clocks_follow(cx);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            Some(_) => {
                self.bren_follow(cx);
                match standby::mode(self.cr1, self.bren) {
                    Some(cause) => self.standby_enter(cause, cx),
                    None => self.stop_enter(cx),
                }
            }
            None => self.stop_wake(cx),
        }
    }

    /// Table 110: PWR_S3WU "is generated only when STOP3 mode is selected".
    /// It is PWR's only interrupt, 77, and so its line 0.
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.requests)
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// Every reset puts the registers back, but for PWR_CR3's FSTEN and
    /// PWR_SR's SBF, which only a power-on reset clears (sections 10.10.3 and
    /// 10.10.15), or Shutdown. What Standby keeps, [`standby`] has. Shutdown
    /// keeps what wakes the chip and the pulls until the wake-up. The chip puts
    /// back what is shared.
    // TODO: measure on hardware how long the regulator takes to change to the
    // LDO in a reset. The model changes it at once.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.is_stopped && matches!(cause, Reset::External | Reset::Watchdog) {
            self.stop_2_reset_check(cx);
        }
        (self.stopf, self.starts, self.requests) = (false, None, false);
        self.is_stopped = false;
        cx.drive(self.pins_off, Drive::Low);
        self.bus_clocks.iter_mut().for_each(|clock| clock.switch(true, cx));
        (self.cr2, self.cr4, self.svmcr, self.vos) = (0, 0, 0, 0);
        self.valid.iter().for_each(|&(driver, _)| cx.drive(driver, Drive::Low));
        self.usb_pads_follow(cause == Reset::Standby, cx);
        self.regulator_at = Time::ZERO;
        // Section 10.10.9: "System reset: not affected".
        self.bren &= cause != Reset::PowerOn;
        if matches!(cause, Reset::PowerOn | Reset::Shutdown) {
            (self.fsten, self.sbf) = (false, false);
        }
        if matches!(cause, Reset::Standby | Reset::Shutdown) {
            self.standby = Standby::Entering;
            self.shutdown = cause == Reset::Shutdown;
            if !self.shutdown {
                self.sbf = true;
                cx.shared_mut::<Shared>().standby = standby::mode(self.cr1, self.bren);
            }
            return Ok(());
        }
        self.standby = Standby::No;
        self.kept_clear(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
