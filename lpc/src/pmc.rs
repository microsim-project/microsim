//! PMC, the power management controller: UM11126 rev 2.8 chapter 13.
//!
//! PDRUNCFG0 powers the oscillators and the PLLs up, with a second register
//! that sets its bits and a third that clears them, and RTCOSC32K selects the
//! 32 kHz clock of the chip. What they come to is in [`crate::clocks`].
//!
//! A crystal oscillator that is powered up looks for its crystal on the board.
//! The chip has load capacitors for it (data sheet sections 13.3 and 13.4), so
//! one without capacitors on the board is no finding. The 32 kHz one does not
//! run without a crystal. NXP's SDK powers it up on any board that uses USB1.
//!
//! The 32 kHz FRO also runs while RTC_OSC_PD of the RTC's CTRL is 0, as after
//! reset, or OSC32KPD of OSTIMER (table 311). By tables 310 and 569 these bits
//! power the crystal oscillator too. Here PDEN_XTAL32K has to start that, and
//! they keep it running, also through a reset.
//!
//! DCDC0 sets the voltage of the DC-DC converter, which limits the system
//! clock, and LDOPMU that of the always-on domain, which does nothing here. Of
//! both, only the fields that NXP's power library sets can change.
//!
//! STATUSCLK shows whether the 32 kHz crystal oscillator runs.
//!
//! AOREG1 has the cause of the last reset, which the boot ROM puts there. A
//! reset that the core asks for through AIRCR.SYSRESETREQ and one through
//! SYSCON's SWR_RESET have a flag each. RESETCTRL lets the latter through.
//!
//! # Deep-sleep mode
//!
//! CPU0 goes into it by the boot ROM: see [`crate::power`]. "The main clock and
//! all peripheral clocks are disabled" (section 13.3.4), and the analog blocks
//! that the firmware does not exclude are powered down. What counts an
//! oscillator that stays on counts on. RAM, registers and pins stay as they
//! are. The pins still reach the interrupts.
//!
//! An interrupt of a wake-up source ends the mode, and the CPU goes on 64 us
//! after that, as the data sheet rev 2.5 table 28 has it. The model takes that
//! for a fixed time. The blocks that PDRUNCFG0 powers up start again at once: a
//! PLL has to lock, and a crystal to start. The 1 MHz FRO and the FRO run.
//!
//! An MRT or an SCTimer that counts stands still in the mode, and so does an
//! OS event timer without its oscillator. These are findings.
//!
//! # Deep power-down mode
//!
//! The boot ROM goes into it too. "Power and clocks are shut off to the entire
//! chip with the exception of the PMC, the RTC and the OS Event Timer" (section
//! 13.3.6), which count on with the 32 kHz oscillator. The RAMs that the
//! firmware does not have retained lose what they hold, and the pins are let
//! go, but for RESETN and the four wake-up pins. These have the pulls of
//! MISCCTRL and WAKEUPIOCTRL.
//!
//! An edge on a wake-up pin, the RTC, the OS event timer and RESETN wake the
//! chip, which "goes through the entire reset process". The program starts 4.6
//! ms later: see [`crate::boot`]. BOOTMODE, AOREG1 and WAKEIOCAUSE say what it
//! was. By erratum WAKEIO.1 (ES_LPC55S6x rev 2.9 section 3.21), WAKEIOCAUSE
//! also has each pin that wakes the chip by a falling edge, whatever woke it.
//! So does AOREG1 have DPDRESET_WAKEUPIO then, as NXP's `fsl_power.h` warns of.
//!
//! DPDWAKEUPRESETENABLE of RESETCTRL has no model. NXP's power library leaves
//! it clear, and the chip wakes.
//!
//! # What is not modelled
//!
//! A fault: a clock on the pins of an oscillator in place of a
//! crystal, the dividers of the RTC's clocks, the calibration of the
//! regulators, the brown-out detectors with their resets, WAKUPIO_RST of
//! MISCCTRL, the modes without a model in [`crate::power`], and deep-sleep mode
//! that the chip goes into while CPU1, a DMA, the flash controller,
//! the hash engine, the PUF or a connected USB device may have something to do.
//! The comparator is in [`crate::comparator`]. The other analog blocks
//! that PDRUNCFG0 powers up have no model, so that powering one changes nothing
//! here.
// TODO: the documents do not say how long a crystal takes to start. One that
// gives no time of its own takes `MAIN_START` or `SLOW_START`. Measure both.
// TODO: measure whether RTC_OSC_PD or OSC32KPD alone starts the 32 kHz crystal
// oscillator. TODO: tables 297 and 311 leave the watchdog out of the resets
// that reset RESETCTRL and PDRUNCFG0. Here it does too. Measure that with the
// WWDT. TODO: measure on hardware how long the PLLs and the crystals take after
// deep-sleep mode, and the wake-up time from other sources than a pin interrupt
// and with more blocks powered up, for which table 28 has none. TODO: measure
// for deep power-down mode: whether each source takes as long to wake the chip
// as RESETN, for which table 28 has the time, whether AOREG1 has
// DPDRESET_WAKEUPIO with a falling edge as the only source besides the one that
// woke the chip, what WAKEIOCAUSE has after RESETN, whether the chip wakes
// without DPDWAKEUPRESETENABLE, and whether WAKEUP_IRQ, by table 8 for
// power-down mode, is requested after it.

use microsim_core::Finding;
use microsim_core::chip::oscillator::{Pins, crystal_circuit};
use microsim_core::peripheral::{BusCx, MemoryRequest, Reset, WaitFor};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Cursor, Drive, Level};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{Crystal, RESERVED};
use crate::comparator::{self, COMP_RESET};
use crate::pads::{WAKE_UP, pins_power_down};
use crate::power::{LowPower, RAMS, WAKEUP_OS_EVENT_TIMER, WAKEUP_RTC, WAKEUPIOCTRL as PINS};

const STATUS: u32 = 0x04;
const RESETCTRL: u32 = 0x08;
const DCDC0: u32 = 0x10;
const LDOPMU: u32 = 0x1C;
const REFFASTWKUP: u32 = 0x40;
const COMP: u32 = 0x50;
const WAKEUPIOCTRL: u32 = 0x64;
const WAKEIOCAUSE: u32 = 0x68;
const STATUSCLK: u32 = 0x74;
const AOREG1: u32 = 0x84;
const MISCCTRL: u32 = 0x90;
const RTCOSC32K: u32 = 0x98;
const OSTIMER: u32 = 0x9C;
const PDRUNCFG0: u32 = 0xB8;
const PDRUNCFGSET0: u32 = 0xC0;
const PDRUNCFGCLR0: u32 = 0xC8;
const SRAMCTRL: u32 = 0xD4;

/// STATUS (table 296): FSMMAIN, which is ACTIVE whenever a program reads it,
/// and BOOTMODE.
const ACTIVE: u32 = 1;
const BOOTMODE_AT: u32 = 18;
const FROM_DEEP_SLEEP: u32 = 1;
const FROM_DEEP_POWER_DOWN: u32 = 3;

/// REFFASTWKUP (table 302) and SRAMCTRL (table 314), which do nothing here.
const REFFASTWKUP_BITS: u32 = 3;
const REFFASTWKUP_RESET: u32 = 1;
const SRAMCTRL_BITS: u32 = 0x1FF;
const SRAMCTRL_RESET: u32 = 1;
/// The bits of MISCCTRL (table 308) that do nothing here: LDODEEPSLEEPREF,
/// LDOMEMHIGHZMODE, LOWPWR_FLASH_BUF and DISABLE_BLEED.
const MISCCTRL_IDLE: u32 = 7 | 1 << 12;
/// MODEWAKEUP0, the first of four bits of MISCCTRL and of WAKEUPIOCTRL (table
/// 305).
const MODEWAKEUP_AT: u32 = 8;
const MISCCTRL_BITS: u32 = MISCCTRL_IDLE | 0xF << MODEWAKEUP_AT;

/// RESETCTRL (table 297). Bits 0 to 2 let resets through that have no model.
const SWRRESETENABLE: u32 = 1 << 3;

/// DCDC0 (table 298), whose VOUT is in steps of 25 mV. Table 295 has another
/// reset value, which the fields' own, the SVD and the SDK contradict.
const DCDC0_RESET: u32 = 0x010C_4E68;
const VOUT_AT: u32 = 17;
const VOUT: u32 = 0xF << VOUT_AT;
const VOUT_MAX: u32 = 0b1010;

/// LDOPMU (table 300).
const LDOPMU_RESET: u32 = 0x010E_F718;
const VADJ: u32 = 0x1F;
const VADJ_BOOST: u32 = 0x1F << 10;

/// The flags of AOREG1 (section 13.4.13).
const POR: u32 = 1 << 4;
const PADRESET: u32 = 1 << 5;
const BODRESET: u32 = 1 << 6;
const SYSTEMRESET: u32 = 1 << 7;
const WDTRESET: u32 = 1 << 8;
const SWRRESET: u32 = 1 << 9;
const DPDRESET_WAKEUPIO: u32 = 1 << 10;
const DPDRESET_RTC: u32 = 1 << 11;
const DPDRESET_OSTIMER: u32 = 1 << 12;

/// STATUSCLK (table 307). Bit 1 is reserved and reads as 1 after reset.
const XTAL32KOK: u32 = 1;
const XTAL32KOSCFAILURE: u32 = 1 << 2;
const STATUSCLK_RESET: u32 = 0x6;

/// RTCOSC32K (table 309): SEL. The dividers are the RTC's.
const SEL: u32 = 1;
const RTCOSC32K_RESET: u32 = 0x03FF_0008;

/// OSTIMER (table 310).
pub(crate) const SOFTRESET: u32 = 1 << 0;
pub(crate) const CLOCKENABLE: u32 = 1 << 1;
pub(crate) const DPDWAKEUPENABLE: u32 = 1 << 2;
pub(crate) const OSC32KPD: u32 = 1 << 3;
pub(crate) const OSTIMER_RESET: u32 = OSC32KPD;

/// PDRUNCFG0 (table 311). A block is powered up while its bit is 0.
pub(crate) const PDEN_FRO32K: u32 = 1 << 6;
pub(crate) const PDEN_XTAL32K: u32 = 1 << 7;
const PDEN_XTAL32M: u32 = 1 << 8;
pub(crate) const PDEN_PLL0: u32 = 1 << 9;
pub(crate) const PDEN_PLL1: u32 = 1 << 10;
pub(crate) const PDEN_USBFSPHY: u32 = 1 << 11;
/// The high-speed PHY, which needs its regulator too.
pub(crate) const PDEN_USBHSPHY: u32 = 1 << 12 | 1 << 18;
pub(crate) const PDEN_COMP: u32 = 1 << 13;
pub(crate) const PDEN_AUXBIAS: u32 = 1 << 19;
const PDEN_LDOXO32M: u32 = 1 << 20;
pub(crate) const PDEN_PLL0_SSCG: u32 = 1 << 23;
/// The main crystal oscillator needs its regulator too.
pub(crate) const MAIN: u32 = PDEN_XTAL32M | PDEN_LDOXO32M;
/// Its value after reset, by table 295.
pub(crate) const PDRUNCFG0_RESET: u32 = 0x00DE_FFC4;
/// The bits of the blocks. The others are reserved.
pub(crate) const PDEN: u32 = 0x00DC_3FC8;

/// The frequencies of the main crystal (data sheet section 7.22.1).
const MAIN_HZ: std::ops::RangeInclusive<u64> = 16_000_000..=32_000_000;
const SLOW_HZ: u64 = 32_768;
const MAIN_START: Time = Time::from_us(1_000);
const SLOW_START: Time = Time::from_us(500_000);

/// From an event in deep-sleep mode to a handler's first instructions, in
/// microseconds (data sheet table 28).
const DEEP_SLEEP_WAKE_US: u64 = 64;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "STATUS", offset: STATUS, reset: None },
    Modelled { name: "RESETCTRL", offset: RESETCTRL, reset: Some(0) },
    Modelled { name: "DCDC0", offset: DCDC0, reset: Some(DCDC0_RESET) },
    Modelled { name: "LDOPMU", offset: LDOPMU, reset: Some(LDOPMU_RESET) },
    Modelled { name: "REFFASTWKUP", offset: REFFASTWKUP, reset: Some(REFFASTWKUP_RESET) },
    Modelled { name: "COMP", offset: COMP, reset: Some(COMP_RESET) },
    Modelled { name: "WAKEUPIOCTRL", offset: WAKEUPIOCTRL, reset: Some(0) },
    Modelled { name: "WAKEIOCAUSE", offset: WAKEIOCAUSE, reset: Some(0) },
    Modelled { name: "STATUSCLK", offset: STATUSCLK, reset: Some(STATUSCLK_RESET) },
    // What the boot ROM leaves in it.
    Modelled { name: "AOREG1", offset: AOREG1, reset: None },
    Modelled { name: "MISCCTRL", offset: MISCCTRL, reset: Some(0) },
    Modelled { name: "RTCOSC32K", offset: RTCOSC32K, reset: Some(RTCOSC32K_RESET) },
    Modelled { name: "OSTIMER", offset: OSTIMER, reset: Some(OSTIMER_RESET) },
    Modelled { name: "PDRUNCFG0", offset: PDRUNCFG0, reset: Some(PDRUNCFG0_RESET) },
    Modelled { name: "PDRUNCFGSET0", offset: PDRUNCFGSET0, reset: None },
    Modelled { name: "PDRUNCFGCLR0", offset: PDRUNCFGCLR0, reset: None },
    Modelled { name: "SRAMCTRL", offset: SRAMCTRL, reset: Some(SRAMCTRL_RESET) },
];

/// The registers of the PMC.
pub(crate) struct Pmc {
    /// XTAL32M_P and XTAL32M_N, and XTAL32K_P and XTAL32K_N, if the package has
    /// them.
    main: Option<Pins>,
    slow: Option<Pins>,
    resetctrl: u32,
    dcdc0: u32,
    ldopmu: u32,
    pdruncfg0: u32,
    miscctrl: u32,
    sramctrl: u32,
    /// BOOTMODE of STATUS.
    boot_mode: u32,
    /// The flag of the last reset in AOREG1, if that was one of the chip's.
    cause: Option<u32>,
    /// The core asked for the reset that comes.
    core_asked: bool,
    /// What not every reset resets.
    kept: Kept,
    /// The clocks of the always-on domain are to go on after a reset.
    resumes: bool,
    /// Deep power-down mode, from before the chip goes into it on.
    down: Option<Down>,
}

/// Deep power-down mode.
struct Down {
    mode: LowPower,
    /// PDRUNCFG0 in it.
    powered_down: u32,
    /// What the chip does to the wake-up pins.
    pulls: [Drive; WAKE_UP.len()],
    /// The chip is in it.
    is_in: bool,
    /// The cycle in which the pins were let go.
    since: Option<u64>,
    /// The levels that the wake-up pins had last, from the cycle after that.
    cursors: Option<[Cursor; WAKE_UP.len()]>,
    /// What has woken the chip: the wake-up pins, a bit for each, and the
    /// others, as [`LowPower::sources`] has them.
    woken: u32,
    sources: u64,
}

impl Down {
    /// Whether WAKEUPIOCTRL has an edge of `pin` to `level` wake the chip.
    fn has_edge(&self, pin: usize, level: Level) -> bool {
        let edges = self.mode.pins >> (2 * pin) & 3;
        match level {
            Level::High => edges & 1 != 0,
            Level::Low => edges & 2 != 0,
            _ => false,
        }
    }

    /// The pins with an edge that wakes the chip, which the package has.
    fn watched(&self, cx: &BusCx) -> Vec<usize> {
        let pads = &cx.shared::<Shared>().pads;
        let watched = |&pin: &usize| {
            self.mode.pins >> (2 * pin) & 3 != 0 && pads.pin(WAKE_UP[pin]).is_bonded()
        };
        (0..WAKE_UP.len()).filter(watched).collect()
    }

    /// Take in the edges of the wake-up pins, from the cycle after they were
    /// let go on.
    fn pins_watch(&mut self, cx: &mut BusCx) {
        let now = cx.time();
        let is_first = self.cursors.is_none();
        let mut cursors = self.cursors.unwrap_or([Cursor::START; WAKE_UP.len()]);
        for pin in self.watched(cx) {
            let input = cx.shared::<Shared>().pads.pin(WAKE_UP[pin]).input();
            let Some((net, input)) = input else { continue };
            let mut levels = Vec::new();
            if is_first {
                cursors[pin] = cx.nets.reading_cursor(input, now);
                levels.push((now, cx.nets.reading_at(input, now)));
            } else {
                let changes = cx.nets.reading_changes_since(input, &mut cursors[pin], now);
                levels.extend(changes.map(|change| (change.time, change.to)));
            }
            for (time, level) in levels {
                if let Some(finding) = Finding::unclear_input(level, net, time, WAKE_UP_PIN) {
                    cx.report(finding);
                }
                if !is_first && self.has_edge(pin, level) {
                    self.woken |= 1 << pin;
                }
            }
        }
        self.cursors = Some(cursors);
    }

    /// WAKEIOCAUSE after the mode, with the pins that erratum WAKEIO.1 adds.
    fn pin_causes(&self) -> u32 {
        let falling = (0..WAKE_UP.len()).filter(|pin| self.mode.pins >> (2 * pin) & 2 != 0);
        falling.fold(self.woken, |causes, pin| causes | 1 << pin)
    }
}

/// What a finding of a wake-up pin names as having noticed it.
const WAKE_UP_PIN: &str = "a wake-up pin in deep power-down mode";

#[derive(Clone, Copy)]
struct Kept {
    rtcosc32k: u32,
    /// XTAL32KOSCFAILURE.
    failure: bool,
    /// The 32 kHz crystal oscillator and what the RTC says of it, as they were
    /// last. The RTC has it run through a reset.
    slow_crystal: Option<Crystal>,
    rtc_oscillator: bool,
    /// OSTIMER.
    ostimer: u32,
    reffastwkup: u32,
    wakeupioctrl: u32,
    wakeiocause: u32,
}

impl Kept {
    const RESET: Kept = Kept {
        rtcosc32k: RTCOSC32K_RESET,
        failure: true,
        slow_crystal: None,
        rtc_oscillator: true,
        ostimer: OSTIMER_RESET,
        reffastwkup: REFFASTWKUP_RESET,
        wakeupioctrl: 0,
        wakeiocause: 0,
    };
}

impl Pmc {
    /// The controller of a chip with the main crystal between the pins `main`
    /// and the one of 32 kHz between `slow`.
    pub fn new(main: Option<Pins>, slow: Option<Pins>) -> Pmc {
        Pmc {
            main,
            slow,
            resetctrl: 0,
            dcdc0: DCDC0_RESET,
            ldopmu: LDOPMU_RESET,
            pdruncfg0: PDRUNCFG0_RESET,
            miscctrl: 0,
            sramctrl: SRAMCTRL_RESET,
            boot_mode: 0,
            cause: Some(POR),
            core_asked: false,
            kept: Kept::RESET,
            resumes: true,
            down: None,
        }
    }

    /// Have PDRUNCFG0 be `value`: power blocks up and down.
    fn power(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if (value ^ PDRUNCFG0_RESET) & !PDEN != 0 {
            return Err(Refused::Unmodelled("a change of a reserved bit of PDRUNCFG0"));
        }
        let before = cx.shared::<Shared>().clocks;
        let changed = before.powered_down ^ value;
        let mut clocks = before.powered(value);
        if changed & MAIN != 0 {
            clocks.main_crystal = match value & MAIN {
                0 => {
                    let crystal = crystal_find(self.main, MAIN_START, cx)?;
                    let crystal = crystal.ok_or(Refused::Unmodelled(MISSING_MAIN))?;
                    if !MAIN_HZ.contains(&crystal.hz) {
                        return Err(Refused::Unmodelled(
                            "a main crystal outside the 16 to 32 MHz of the data sheet",
                        ));
                    }
                    Some(crystal)
                }
                _ => None,
            };
        }
        if changed & PDEN_XTAL32K != 0 {
            clocks.slow_crystal = match value & PDEN_XTAL32K {
                0 if clocks.slow_crystal.is_none() => {
                    let crystal = crystal_find(self.slow, SLOW_START, cx)?;
                    if crystal.is_some_and(|crystal| crystal.hz != SLOW_HZ) {
                        return Err(Refused::Unmodelled(
                            "a crystal of the 32 kHz oscillator of other than 32.768 kHz",
                        ));
                    }
                    crystal
                }
                _ => clocks.slow_crystal,
            };
        }
        clocks.set(cx)?;
        self.pdruncfg0 = value;
        Ok(())
    }

    /// Take the supply from what has none in deep power-down mode, and then
    /// reset the chip again once something wakes it.
    fn power_down_follow(&mut self, cx: &mut BusCx) {
        let Some(down) = self.down.as_mut().filter(|down| down.is_in) else { return };
        let Some(since) = down.since else {
            down.since = Some(cx.cycle);
            for (ram, (addr, len)) in RAMS.into_iter().enumerate() {
                if down.mode.retained >> ram & 1 == 0 {
                    cx.memory(MemoryRequest::PowerOffPart { addr, len });
                }
            }
            pins_power_down(cx, down.pulls);
            return;
        };
        if cx.cycle == since {
            return;
        }
        down.pins_watch(cx);
        down.sources = cx.shared::<Shared>().woken_by;
        if down.woken != 0 || down.sources != 0 {
            cx.hold_in_reset_again(Reset::Standby);
        }
    }
}

/// The flags of AOREG1 for what has woken the chip: `pins`, and the `sources`
/// of [`LowPower::sources`].
fn wake_flags(pins: u32, sources: u64) -> u32 {
    let flags = [
        (pins != 0, DPDRESET_WAKEUPIO),
        (sources & WAKEUP_RTC != 0, DPDRESET_RTC),
        (sources & WAKEUP_OS_EVENT_TIMER != 0, DPDRESET_OSTIMER),
    ];
    flags.into_iter().filter(|(is_set, _)| *is_set).map(|(_, flag)| flag).sum()
}

/// What MISCCTRL and WAKEUPIOCTRL have the chip do to the wake-up pins (table
/// 305).
fn wake_up_pulls(miscctrl: u32, pins: u32) -> Result<[Drive; WAKE_UP.len()], Refused> {
    let mut pulls = [Drive::HighZ; WAKE_UP.len()];
    for (pull, bit) in pulls.iter_mut().zip(MODEWAKEUP_AT..) {
        *pull = match (miscctrl >> bit & 1, pins >> bit & 1) {
            (0, 0) => Drive::HighZ,
            (1, 0) => Drive::PullDown,
            (0, _) => Drive::PullUp,
            _ => return Err(Refused::Unmodelled("the reserved MODEWAKEUP of a wake-up pin")),
        };
    }
    Ok(pulls)
}

/// Have the register `field` be `value`, if that is only of `bits`.
fn held(field: &mut u32, value: u32, bits: u32) -> Result<(), Refused> {
    if value & !bits != 0 {
        return Err(Refused::Unmodelled(RESERVED));
    }
    *field = value;
    Ok(())
}

const OTHER_CLOCK: &str = "a low-power mode on another system clock than the 12 MHz FRO";

const MISSING_MAIN: &str =
    "the main crystal oscillator on a board without a crystal between XTAL32M_P and XTAL32M_N";

/// The crystal between `pins`, which starts now and takes the time `start` if
/// it gives none of its own.
fn crystal_find(pins: Option<Pins>, start: Time, cx: &BusCx) -> Result<Option<Crystal>, Refused> {
    let circuit = match pins {
        Some(pins) => crystal_circuit(cx.nets, pins)?,
        None => None,
    };
    Ok(circuit.map(|circuit| Crystal {
        hz: circuit.crystal.frequency.as_hz(),
        ready_at: cx.time() + circuit.crystal.start_up.unwrap_or(start),
    }))
}

impl Block for Pmc {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            STATUSCLK => {
                let runs = cx.shared::<Shared>().clocks.slow_crystal;
                let runs = runs.is_some_and(|crystal| cx.time() >= crystal.ready_at);
                let failure = if self.kept.failure { XTAL32KOSCFAILURE } else { 0 };
                let ok = if runs { XTAL32KOK } else { 0 };
                Ok(STATUSCLK_RESET & !XTAL32KOSCFAILURE | failure | ok)
            }
            STATUS => Ok(ACTIVE | self.boot_mode << BOOTMODE_AT),
            REFFASTWKUP => Ok(self.kept.reffastwkup),
            WAKEUPIOCTRL => Ok(self.kept.wakeupioctrl),
            WAKEIOCAUSE => Ok(self.kept.wakeiocause),
            MISCCTRL => Ok(self.miscctrl),
            SRAMCTRL => Ok(self.sramctrl),
            RESETCTRL => Ok(self.resetctrl),
            DCDC0 => Ok(self.dcdc0),
            LDOPMU => Ok(self.ldopmu),
            COMP => comparator::control_read(cx),
            AOREG1 => self
                .cause
                .ok_or(Refused::Unmodelled("AOREG1 after a reset the LPC55S69 cannot have")),
            RTCOSC32K => Ok(self.kept.rtcosc32k),
            OSTIMER => Ok(cx.shared::<Shared>().clocks.ostimer),
            PDRUNCFG0 => Ok(self.pdruncfg0),
            PDRUNCFGSET0 | PDRUNCFGCLR0 => {
                Err(Refused::Unmodelled("a read of a register that is only written"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            RESETCTRL if value & !SWRRESETENABLE != 0 => Err(Refused::Unmodelled(
                "a reset by a brown-out detector or from deep power-down, or a reserved bit",
            )),
            RESETCTRL => {
                self.resetctrl = value;
                cx.shared_mut::<Shared>().software_reset = value != 0;
                Ok(())
            }
            // "The values written to this register should not be changed", but
            // for the voltages that POWER_SetVoltageForFreq sets.
            DCDC0 if (value ^ DCDC0_RESET) & !VOUT != 0 => {
                Err(Refused::Unmodelled("a change of DCDC0 but of VOUT"))
            }
            DCDC0 => {
                let vout = (value & VOUT) >> VOUT_AT;
                if vout > VOUT_MAX {
                    return Err(Refused::Unmodelled("a VOUT of DCDC0 that it does not have"));
                }
                let mut clocks = cx.shared::<Shared>().clocks;
                clocks.dcdc_mv = 950 + 25 * vout;
                clocks.set(cx)?;
                self.dcdc0 = value;
                Ok(())
            }
            LDOPMU if (value ^ LDOPMU_RESET) & !(VADJ | VADJ_BOOST) != 0 => {
                Err(Refused::Unmodelled("a change of LDOPMU but of VADJ and VADJ_BOOST"))
            }
            COMP => comparator::control_write(value, cx),
            LDOPMU => {
                self.ldopmu = value;
                Ok(())
            }
            REFFASTWKUP => held(&mut self.kept.reffastwkup, value, REFFASTWKUP_BITS),
            SRAMCTRL => held(&mut self.sramctrl, value, SRAMCTRL_BITS),
            WAKEUPIOCTRL => held(&mut self.kept.wakeupioctrl, value, PINS),
            WAKEIOCAUSE => Err(Refused::Unmodelled("a write to WAKEIOCAUSE")),
            MISCCTRL if value & !MISCCTRL_BITS != 0 => {
                Err(Refused::Unmodelled("WAKUPIO_RST of MISCCTRL, or a reserved bit"))
            }
            MISCCTRL => held(&mut self.miscctrl, value, MISCCTRL_BITS),
            STATUS => Err(Refused::Unmodelled("a write to a register that is only read")),
            // "Though it is readable and writable, it can not be modified by
            // any application."
            AOREG1 => Err(Refused::Unmodelled("a write to the boot ROM's AOREG1")),
            STATUSCLK => {
                self.kept.failure &= value & XTAL32KOSCFAILURE == 0;
                Ok(())
            }
            RTCOSC32K if (value ^ RTCOSC32K_RESET) & !SEL != 0 => {
                Err(Refused::Unmodelled("a change of the dividers of the RTC's clocks"))
            }
            RTCOSC32K => {
                let mut clocks = cx.shared::<Shared>().clocks;
                clocks.on_slow_crystal = value & SEL != 0;
                clocks.set(cx)?;
                self.kept.rtcosc32k = value;
                Ok(())
            }
            OSTIMER if value & !(SOFTRESET | CLOCKENABLE | DPDWAKEUPENABLE | OSC32KPD) != 0 => {
                Err(Refused::Unmodelled(RESERVED))
            }
            OSTIMER => {
                let mut clocks = cx.shared::<Shared>().clocks;
                clocks.ostimer = value;
                clocks.set(cx)
            }
            PDRUNCFG0 => self.power(value, cx),
            // "Writing ones to this register sets the corresponding bit or bits
            // in the PDRUNCFG0 register, if they are implemented."
            PDRUNCFGSET0 => self.power(self.pdruncfg0 | value & PDEN, cx),
            PDRUNCFGCLR0 => self.power(self.pdruncfg0 & !(value & PDEN), cx),
            _ => Err(Refused::NoModel),
        }
    }

    /// RTCOSC32K, OSTIMER and STATUSCLK are "Reset by: PoR, Brown Out Detectors
    /// reset", WAKEUPIOCTRL by "PoR, Pin Reset, and Software Reset" and
    /// PDRUNCFG0 by every reset.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) {
        match cause {
            Reset::PowerOn => self.kept = Kept::RESET,
            Reset::BrownOut => {
                let Kept { slow_crystal, rtc_oscillator, .. } = self.kept;
                self.kept = Kept { slow_crystal, rtc_oscillator, ..Kept::RESET };
            }
            Reset::External | Reset::Software => self.kept.wakeupioctrl = 0,
            _ => {}
        }
        // The first reset of two is into the mode, the second out of it.
        let down = self.down.take();
        let enters = cause == Reset::Standby && down.as_ref().is_some_and(|down| !down.is_in);
        let woken = down.as_ref().filter(|down| cause == Reset::Standby && down.is_in);
        let is_cold = down.as_ref().is_some_and(|down| down.is_in);
        if let Some(down) = woken {
            self.kept.wakeiocause = down.pin_causes();
        }
        self.cause = match cause {
            Reset::PowerOn => Some(POR),
            Reset::External => Some(PADRESET),
            Reset::BrownOut => Some(BODRESET),
            Reset::Watchdog => Some(WDTRESET),
            Reset::Software if self.core_asked => Some(SYSTEMRESET),
            Reset::Software => Some(SWRRESET),
            Reset::Standby => woken.map(|down| wake_flags(down.pin_causes(), down.sources)),
            _ => None,
        };
        self.core_asked = false;
        self.resetctrl = 0;
        (self.dcdc0, self.ldopmu) = (DCDC0_RESET, LDOPMU_RESET);
        self.pdruncfg0 = PDRUNCFG0_RESET;
        (self.miscctrl, self.sramctrl) = (0, SRAMCTRL_RESET);
        self.boot_mode = if woken.is_some() { FROM_DEEP_POWER_DOWN } else { 0 };
        let shared = cx.shared_mut::<Shared>();
        shared.is_cold = is_cold;
        let clocks = &mut shared.clocks;
        if let Some(mut down) = down.filter(|_| enters) {
            down.is_in = true;
            shared.power_down = Some(down.mode);
            clocks.powered_down = down.powered_down;
            self.down = Some(down);
        }
        clocks.on_slow_crystal = self.kept.rtcosc32k & SEL != 0;
        clocks.slow_crystal = self.kept.slow_crystal;
        clocks.rtc_oscillator = self.kept.rtc_oscillator;
        clocks.ostimer = self.kept.ostimer;
        clocks.slow_crystal_settle();
        self.resumes = true;
    }

    fn sleep(&mut self, low_power: LowPower, cx: &mut BusCx) -> Result<(), Refused> {
        let clocks = cx.shared::<Shared>().clocks;
        if !clocks.is_on_fro_12m() {
            return Err(Refused::Unmodelled(OTHER_CLOCK));
        }
        clocks.in_deep_sleep(low_power.off).set(cx)
    }

    /// What keeps its supply is reset as the chip goes into the mode, and then
    /// again as it wakes.
    fn power_down(&mut self, mode: LowPower, cx: &mut BusCx) -> Result<(), Refused> {
        if !cx.shared::<Shared>().clocks.is_on_fro_12m() {
            return Err(Refused::Unmodelled(OTHER_CLOCK));
        }
        let pulls = wake_up_pulls(self.miscctrl, mode.pins)?;
        // Those of the 32 kHz oscillators stay powered up that the firmware
        // has.
        let slow = PDEN_FRO32K | PDEN_XTAL32K;
        let powered_down = PDRUNCFG0_RESET & !slow | (self.pdruncfg0 | mode.off) & slow;
        self.kept.wakeupioctrl = mode.pins;
        self.down = Some(Down {
            mode,
            powered_down,
            pulls,
            is_in: false,
            since: None,
            cursors: None,
            woken: 0,
            sources: 0,
        });
        cx.hold_in_reset(Reset::Standby);
        Ok(())
    }

    /// The blocks that PDRUNCFG0 powers up start again, and the core goes on
    /// once the chip is awake.
    fn wake(&mut self, cx: &mut BusCx) -> Result<(), Refused> {
        self.power(self.pdruncfg0, cx)?;
        self.boot_mode = FROM_DEEP_SLEEP;
        let hz = cx.shared::<Shared>().clocks.system(cx.time()).map_err(Refused::Unmodelled)?.hz;
        cx.core_halt((hz * DEEP_SLEEP_WAKE_US).div_ceil(1_000_000));
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        let clocks = cx.shared::<Shared>().clocks;
        (self.kept.slow_crystal, self.kept.rtc_oscillator) =
            (clocks.slow_crystal, clocks.rtc_oscillator);
        self.kept.ostimer = clocks.ostimer;
        if std::mem::take(&mut self.resumes) {
            clocks.functions_resume(cx);
        }
        self.power_down_follow(cx);
    }

    fn waits(&self, cx: &BusCx) -> Vec<WaitFor> {
        let Some(down) = self.down.as_ref().filter(|down| down.is_in) else { return Vec::new() };
        match (down.since, &down.cursors) {
            (Some(since), None) => vec![WaitFor::Cycle(since + 1)],
            _ => {
                let pads = &cx.shared::<Shared>().pads;
                let net = |pin: usize| pads.pin(WAKE_UP[pin]).input().map(|(net, _)| net);
                down.watched(cx).into_iter().filter_map(net).map(WaitFor::Net).collect()
            }
        }
    }

    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.core_asked = true;
        cx.hold_in_reset(Reset::Software);
        true
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        unreachable!("nothing holds the PMC in reset")
    }
}
