//! The power controller of the STM32U5: RM0456 rev 7 chapter 10, as on the
//! STM32U545, with the timing of DS14216 rev 5, its datasheet.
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
//! peripherals, and [`USV_SET`] the USB. IO2SV does the same for PG2 to PG15,
//! on VDDIO2, which the LQFP64 does not have. It is kept.
//!
//! UVMEN, AVM1EN and AVM2EN switch on the monitors of VDDUSB, which is on VDD's
//! net, and of VDDA (section 10.6.3). VDDUSBRDY, VDDA1RDY and VDDA2RDY then say
//! whether the supply is there, and read 0 without their monitor. A voltage
//! within the limits of a threshold, or an unknown one, is a fault as
//! PWR_SVMSR is read.
// TODO: measure on hardware the "wake-up time" of a monitor (section 10.6.3),
// which DS14216 rev 5 table 35 does not have. The model's is ready at once.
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
//! TrustZone is off, so PWR_SECCFGR and SPRIV in PWR_PRIVCFGR read as 0 and
//! ignore writes, which only a secure access may do (sections 10.10.13 and
//! 10.10.14).
//!
//! Not modelled, and a fault: the booster in ranges 3 and 4, a new range or
//! regulator while the last change goes on, switching off the power of an SRAM,
//! privileged access only (NSPRIV), the PVD, the monitor of
//! VDDIO2, the ICACHE's SRAM switched off in Stop mode (ICRAMPDS),
//! the monitoring of the backup domain (MONEN) and
//! charging VBAT (PWR_BDCR2), reserved bits, accesses with the clock disabled
//! in RCC, byte and half-word accesses, of which section 10.10 says nothing,
//! and the other registers.
// TODO: accesses to PWR_CR1, PWR_CR3, PWR_WUCR1 to PWR_WUCR3, PWR_BDCR1,
// PWR_BDCR2, PWR_WUSR, PWR_WUSCR, PWR_APCR and the pull registers take 14 AHB
// cycles more (sections 10.10.1, 10.10.3, 10.10.6 to 10.10.10 and 10.10.18 to
// 10.10.40). The model has
// none of them.

use std::cmp::Ordering;
use std::task::Waker;

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use self::wake_up::WakeUp;
use super::Standby;
use super::pulls::Pulls;
use crate::gate::Gate;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, gpio, ramcfg,
    reset,
};

pub mod standby;
pub mod stop;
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
}

// PWR_CR1, section 10.10.1.
const LPMS: u32 = 0b111;
const RRSB: u32 = 0b11 << 5;
const ULPMEN: u32 = 1 << 7;
/// SRAM1PD, SRAM2PD and SRAM4PD. The STM32U545 has no other SRAMs.
const SRAM_PD: u32 = 0b1011 << 8;

// PWR_CR2, section 10.10.2.
/// SRAM1PDS1 to SRAM1PDS3, SRAM2PDS1, SRAM2PDS2 and SRAM4PDS.
const SRAM_PDS: u32 = 0b111_0111;
const ICRAMPDS: u32 = 1 << 8;
/// For the SRAMs of the FMAC, the USB and the FDCAN.
const PRAMPDS: u32 = 1 << 11;
/// DC1RAMPDS and PKARAMPDS, for the SRAMs of peripherals without a model.
const OTHER_PDS: u32 = 1 << 9 | 1 << 12;
const SRAM4FWU: u32 = 1 << 13;
const FLASHFWU: u32 = 1 << 14;
const SRDRUN: u32 = 1 << 31;

// PWR_CR3, section 10.10.3.
const REGSEL: u32 = 1 << 1;
const FSTEN: u32 = 1 << 2;

// PWR_VOSR, section 10.10.4.
const BOOSTRDY: u32 = 1 << 14;
const VOSRDY: u32 = 1 << 15;
const VOS: u32 = 0b11 << 16;
const BOOSTEN: u32 = 1 << 18;

// PWR_SVMCR, section 10.10.5.
/// PVDE and PVDLS.
const PVD: u32 = 0b1111 << 4;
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

// PWR_PRIVCFGR, section 10.10.14.
const SPRIV: u32 = 1 << 0;
const NSPRIV: u32 = 1 << 1;

// PWR_SR, section 10.10.15.
const CSSF: u32 = 1 << 0;
const STOPF: u32 = 1 << 1;
const SBF: u32 = 1 << 2;

// PWR_SVMSR, section 10.10.16.
const REGS: u32 = 1 << 1;
const ACTVOSRDY: u32 = 1 << 15;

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

/// The booster of the core's supply, as PWR and RCC share it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Booster {
    /// The nominal frequency of the clock that RCC gives it, and when that is,
    /// or was, ready, if it has one.
    pub clock: Option<(u64, Time)>,
    /// SYSCLK's nominal frequency, once RCC has changed it.
    pub sysclk_hz: u64,
    /// From when the booster may start, while BOOSTEN is set.
    on_at: Option<Time>,
    /// How long it takes to start.
    start_up: Time,
}

impl Booster {
    /// Whether BOOSTEN is set.
    pub fn is_on(&self) -> bool {
        self.on_at.is_some()
    }

    /// Whether BOOSTRDY is set. The booster needs its clock, which it loses
    /// with an HSE that fails. It starts once it has one, as ST's HAL sets
    /// BOOSTEN before it selects PLL1's source.
    // TODO: measure on hardware whether BOOSTRDY drops as the clock stops.
    fn is_ready(&self, now: Time) -> bool {
        let starts = self.on_at.zip(self.clock).map(|(on, (_, clock))| on.max(clock));
        starts.is_some_and(|at| now >= at + self.start_up)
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
    if sysclk_hz > BOOST_FROM_HZ && !cx.shared::<Shared>().booster.is_ready(now) {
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
    svmcr: u32,
    monitors: [Monitor; 3],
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
    /// The address and the size of the backup SRAM.
    backup_sram: Option<(u32, u32)>,
    /// PWR_BDCR1's BREN.
    bren: bool,
    /// When the backup domain was reset, as last seen.
    backup_reset_at: Time,
    /// Where the chip stands with Standby or Shutdown, and which it is.
    standby: Standby,
    shutdown: bool,
    /// PWR requests the interrupt PWR_S3WU.
    requests: bool,
    is_revision_z: bool,
    /// The driver of [`gpio::PINS_OFF`].
    pins_off: DriverId,
    /// The drivers of [`ASV_SET`] and [`USV_SET`].
    asv: DriverId,
    usv: DriverId,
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
    let [asv, usv] = [ASV_SET, USV_SET].map(|signal| {
        let net = cx.signal(signal);
        cx.sim.driver_add(net, Electrical::PLACEHOLDER)
    });
    let woken = cx.signal(reset::WOKEN);
    let woken = cx.sim.driver_add(woken, Electrical::PLACEHOLDER);
    let pwr = Pwr {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        regulators: [Regulator::ldo(cx), Regulator::smps(cx)],
        cr1: 0,
        cr2: 0,
        svmcr: 0,
        monitors: Monitor::all(cx),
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
        backup_sram: chip.backup_sram,
        bren: false,
        backup_reset_at: Time::ZERO,
        standby: Standby::No,
        shutdown: false,
        requests: false,
        is_revision_z: cx.revision.as_ref().is_some_and(|revision| revision.name == "Z"),
        pins_off,
        asv,
        usv,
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

/// Whether BOOSTEN may be set in voltage range `range`.
///
/// Section 10.5.4: PLL1's source is divided to 4 to 16 MHz.
fn boosten_check(booster: &Booster, range: usize) -> Result<(), PeripheralFault> {
    if range > 2 {
        return refused("the booster in voltage range 3 or 4 (PWR_VOSR BOOSTEN)");
    }
    match booster.clock {
        None | Some((4_000_000..=16_000_000, _)) => Ok(()),
        Some(_) => refused(
            "a booster clock outside 4 to 16 MHz (RCC_PLL1CFGR PLL1MBOOST, RM0456 rev 7 section \
             10.5.4)",
        ),
    }
}

/// A monitor of a supply, section 10.6.3.
struct Monitor {
    /// Its bit in PWR_SVMCR and PWR_SVMSR.
    bit: u32,
    /// Its supply and the ground, if the board has rails.
    supply: Option<(NetId, NetId)>,
    /// The lowest and the highest limit of its threshold, falling or rising, in
    /// volts: DS14216 rev 5 table 35.
    threshold: [f64; 2],
    /// What it refuses without a known voltage, and with one at the threshold.
    unknown: &'static str,
    unsure: &'static str,
}

impl Monitor {
    fn all(cx: &Context) -> [Monitor; 3] {
        let rails = cx.sim.rails(cx.sim.component());
        let vddusb = rails.map(|rails| (rails.vcc, rails.gnd));
        let vdda = rails.map(|rails| (cx.vdda.unwrap_or(rails.vcc), rails.gnd));
        [
            Monitor {
                bit: UVMEN,
                supply: vddusb,
                threshold: [1.15, 1.28],
                unknown: "the monitor of VDDUSB with no voltage known for it",
                unsure: "VDDUSB within the limits of VUVM, 1.15 to 1.28 V, as its monitor is read",
            },
            Monitor {
                bit: AVM1EN,
                supply: vdda,
                threshold: [1.58, 1.75],
                unknown: "monitor 1 of VDDA with no voltage known for it",
                unsure: "VDDA within the limits of VAVM1, 1.58 to 1.75 V, as its monitor is read",
            },
            Monitor {
                bit: AVM2EN,
                supply: vdda,
                threshold: [1.73, 1.95],
                unknown: "monitor 2 of VDDA with no voltage known for it",
                unsure: "VDDA within the limits of VAVM2, 1.73 to 1.95 V, as its monitor is read",
            },
        ]
    }

    /// The ready flag, with PWR_SVMCR at `svmcr`.
    fn ready(&self, svmcr: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        if svmcr & self.bit == 0 {
            return Ok(0);
        }
        let [low, high] = self.threshold;
        match self.supply.and_then(|(supply, gnd)| cx.nets.voltage(supply, gnd)) {
            None => refused(self.unknown),
            Some(volts) if volts < low => Ok(0),
            Some(volts) if volts > high => Ok(self.bit),
            Some(_) => Err(PeripheralFault::Undefined { what: self.unsure }),
        }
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
        self.wake_up.clear();
        self.apc = false;
        self.pulls.clear();
        self.pulls.apply(false, cx);
    }

    /// Take a new PWR_CR1, section 10.10.1.
    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & SRAM_PD != 0 {
            return refused("switching off the power of an SRAM (PWR_CR1 SRAM1PD to SRAM4PD)");
        }
        if value & !(LPMS | RRSB | ULPMEN) != 0 {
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
        if value & ICRAMPDS != 0 {
            return refused("the ICACHE's SRAM switched off in Stop mode (PWR_CR2 ICRAMPDS)");
        }
        if value & !(SRAM_PDS | PRAMPDS | OTHER_PDS | SRAM4FWU | FLASHFWU | SRDRUN) != 0 {
            return refused("setting a reserved bit of PWR_CR2");
        }
        self.cr2 = value;
        Ok(())
    }

    /// Take a new PWR_SVMCR, section 10.10.5.
    fn svmcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & PVD != 0 {
            return refused("the PVD (PWR_SVMCR PVDE and PVDLS)");
        }
        if value & IO2VMEN != 0 {
            return refused("the monitor of VDDIO2, which the LQFP64 does not have (IO2VMEN)");
        }
        if value & !(UVMEN | AVM1EN | AVM2EN | ASV | IO2SV | USV) != 0 {
            return refused("setting a reserved bit of PWR_SVMCR");
        }
        self.svmcr = value;
        for (driver, bit) in [(self.asv, ASV), (self.usv, USV)] {
            cx.drive(driver, if value & bit != 0 { Drive::High } else { Drive::Low });
        }
        Ok(())
    }

    /// Take a new PWR_CR3, section 10.10.3.
    fn cr3_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(REGSEL | FSTEN) != 0 {
            return refused("setting a reserved bit of PWR_CR3");
        }
        let smps = value & REGSEL != 0;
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
        if value & !(VOS | VOSRDY | BOOSTRDY | BOOSTEN) != 0 {
            return refused("setting a reserved bit of PWR_VOSR");
        }
        let (old, new) = (range(self.vos), range(value));
        let now = cx.clock.time_of_edge(cx.cycle);
        let regulator = self.regulators[usize::from(self.smps)];
        let changes_regulator = self.changes_regulator(now);
        let Shared { clocks, booster, .. } = cx.shared_mut::<Shared>();
        if new != old && (clocks.is_rising() || changes_regulator) {
            return refused(
                "another voltage range while the voltage or the regulator still changes",
            );
        }
        let boosts = value & BOOSTEN != 0;
        if boosts {
            boosten_check(booster, new)?;
        }
        match new.cmp(&old) {
            Ordering::Greater => clocks.range_set(new)?,
            Ordering::Less => clocks.range_raise(new, now + regulator.rise(old, new)),
            Ordering::Equal => {}
        }
        let was_on = booster.is_on();
        if boosts && !was_on {
            booster.on_at = Some(clocks.rises_until().unwrap_or(now));
            booster.start_up = regulator.step[0];
        } else if !boosts {
            booster.on_at = None;
        }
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
        let booster = shared.booster;
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::CR3 => flag(REGSEL, self.smps) | flag(FSTEN, self.fsten),
            reg::SVMCR => self.svmcr,
            reg::VOSR => {
                let booster =
                    flag(BOOSTEN, booster.is_on()) | flag(BOOSTRDY, booster.is_ready(now));
                self.vos | flag(VOSRDY, ready) | booster
            }
            reg::BDCR1 => flag(BREN, self.bren),
            reg::DBPR => flag(DBP, shared.dbp),
            reg::SVMSR => {
                let smps = self.smps != self.changes_regulator(now);
                let status = self.vos | flag(ACTVOSRDY, ready) | flag(REGS, smps);
                self.monitors.iter().try_fold(status, |status, monitor| {
                    Ok::<_, PeripheralFault>(status | monitor.ready(self.svmcr, cx)?)
                })?
            }
            reg::SR => flag(STOPF, self.stopf) | flag(SBF, self.sbf),
            reg::WUCR1 => self.wake_up.enabled,
            reg::WUCR2 => self.wake_up.low,
            reg::WUCR3 => self.wake_up.selected,
            reg::WUSR => self.wake_up.status(cx),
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
            reg::PRIVCFGR if value & NSPRIV != 0 => {
                refused("privileged access only to PWR (PWR_PRIVCFGR NSPRIV)")
            }
            reg::PRIVCFGR if value & !SPRIV != 0 => {
                refused("setting a reserved bit of PWR_PRIVCFGR")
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
                self.pulls.apply(self.apc, cx);
                Ok(())
            }
            reg::PUCRA..=reg::PDCRJ => {
                let register = offset - reg::PUCRA;
                if self.pulls.bits(register).is_none_or(|bits| value & !bits != 0) {
                    return refused("setting a reserved bit of PWR_PUCRx or PWR_PDCRx");
                }
                self.pulls.value_set(register, value);
                self.pulls.apply(self.apc, cx);
                Ok(())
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
        (self.cr2, self.svmcr, self.vos) = (0, 0, 0);
        cx.drive(self.asv, Drive::Low);
        cx.drive(self.usv, Drive::Low);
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
