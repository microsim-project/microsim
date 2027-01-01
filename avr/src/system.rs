//! The ATmega328P's system registers: sleep mode (SMCR), the MCU's status
//! (MCUSR) and control (MCUCR), and the clock prescaler (CLKPR).
//!
//! The ATtiny24A, 44A and 84A have no SMCR and no EICRA. Their MCUCR has the
//! sleep mode, in other places than SMCR, and the sense control of INT0, of
//! which the model tells the external interrupts (`exint.rs`). [`Control`] says
//! where MCUCR has its bits. The ATtiny13A is like them, but has the bits of
//! the brown-out detector in a register of its own, BODCR. So has the
//! ATtiny2313A, whose MCUCR has the sense control of INT1 too.
//!
//! On a chip with a JTAG interface, MCUCR has JTD, which disables it. The
//! model drives a net of the chip's own high while the interface is enabled
//! (`jtag.rs`).
//!
//! The ports hear of PUD in MCUCR in the same way.
//!
//! On a chip with a clock switch, the model has its registers too
//! (`clock_switch.rs`), which select the clock source, and the PLL's
//! (`pll.rs`), which runs from it.
//!
//! The ATtiny20 and 40 have SM2 in MCUCR too, and BODS, which CCP protects.
//!
//! The ATtiny10 has no MCUCR, and calls MCUSR RSTFLR and CLKPR CLKPSR
//! (DS40002060A sections 9.4.3 and 7.5.3). So do the ATtiny20 and 40.
//!
//! The chip owns its clock: this works out what the new frequency is and
//! from which edge, and asks for the change through [`BusCx`].

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Rails, Square};
use microsim_core::sim::{Rate, Time};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use super::{Shared, Vectors};
use crate::clkcr::{self, CLKCR, Clkcr};
use crate::clkcsr::{CLKCSR, CLKSELR, Clkcsr};
use crate::clock_switch::{self, ClockSwitch, Fused};
use crate::fast_pll::{self, FastPll};
use crate::fuses::{StartUp, SystemClock};
use crate::layout::{Layout, ModelledRegister};
use crate::pll::{self, Pll};
use crate::power::{self, Reduction};
use crate::rc::{RcOscillator, Trim};
use crate::sleep::{self, Mode, Slept};
use crate::usb::bus;
use crate::{ccp, exint, ulp_erratum, xtal1};

/// Sleep mode control register.
pub const SMCR: u16 = 0x53;
const SMCR_SE: u8 = 1 << 0;
const SMCR_MODE: u8 = 0b1110;
/// SM2, of SM2:0.
const SM2: u32 = 0b100;

/// SMCR, on a chip that has it.
pub(crate) const SMCR_REGISTER: ModelledRegister =
    ModelledRegister { name: "SMCR", bytes: &[SMCR], reset: Some(0) };

/// BODCR, DS40002307A section 7.5.1, which has BODS and BODSE on a chip whose
/// MCUCR does not. The ATmega328P has none, and another register that the model
/// does not have at this address.
const BODCR: u16 = 0x50;
/// BODCR, on a chip that has it.
pub(crate) const BODCR_REGISTER: ModelledRegister =
    ModelledRegister { name: "BODCR", bytes: &[BODCR], reset: Some(0) };

/// How long a chip with BODS takes to wake with the brown-out
/// detector off.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BodWakeUp {
    /// [`BOD_WAKE_UP`].
    Fixed,
    /// "The wake-up time from sleep mode will be the same as that for wakeing
    /// up from RESET" (doc2586Q section 7.2): the start-up time from power-down
    /// and the additional delay from a reset.
    AsReset,
}

/// Which bits a chip's MCUCR has besides JTD, and where. A bit that it does not
/// have is 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Control {
    /// PUD.
    pud: u8,
    /// BODS and BODSE.
    bods: u8,
    bodse: u8,
    /// Whether BODCR has those two, and not MCUCR.
    has_bodcr: bool,
    bod_wake_up: BodWakeUp,
    /// Whether it has IVSEL and IVCE.
    has_ivsel: bool,
    /// Whether the chip has CCP, which protects CLKPR and IVSEL in place of
    /// CLKPCE and IVCE.
    has_ccp: bool,
    /// SE, where MCUCR has the sleep mode and not SMCR.
    se: u8,
    /// SM0 and SM1, along with `se`.
    sm: [u8; 2],
    /// The mode of each value of SM1:0, where there is no SM2.
    modes: [Mode; 4],
    /// SM2, where MCUCR has it. SM2:0 select the modes then as those of SMCR
    /// do.
    sm2: u8,
    /// ISC01 and ISC00, the sense control of INT0, and ISC11 and ISC10 where
    /// there is an INT1. They are next to each other, INT0's lowest.
    isc: u8,
    /// The flags of MCUSR but for USBRF.
    reset_flags: u8,
}

impl Control {
    /// The ATmegas' MCUCR, with BODS and BODSE if the chip has a `bod_sleep`:
    /// DS40002061B sections 10.11.2, 12.5.1 and 14.4.1.
    pub fn atmega(bod_sleep: Option<BodWakeUp>) -> Control {
        let (bods, bodse) = if bod_sleep.is_some() { (MCUCR_BODS, MCUCR_BODSE) } else { (0, 0) };
        let bod_wake_up = bod_sleep.unwrap_or(BodWakeUp::Fixed);
        Control {
            pud: MCUCR_PUD,
            bods,
            bodse,
            has_bodcr: false,
            bod_wake_up,
            has_ivsel: true,
            has_ccp: false,
            se: 0,
            sm: [0, 0],
            modes: [Mode::Idle; 4],
            sm2: 0,
            isc: 0,
            reset_flags: MCUSR_FLAGS,
        }
    }

    /// The same without IVSEL and IVCE, as the ATtiny48 and 88 have it, which
    /// have no boot loader section to move the vectors to: doc8008H sections
    /// 7.5.2 and 10.4.1.
    pub fn without_ivsel(self) -> Control {
        Control { has_ivsel: false, ..self }
    }

    /// The MCUCR of a chip without SMCR, with BODS and BODSE if it has a
    /// `bod_sleep`: DS40002269A sections 7.5.1, 9.3.1 and 10.3.1, and doc2586Q
    /// sections 7.5.1, 9.3.1 and 10.4.1.
    pub fn attiny(bod_sleep: Option<BodWakeUp>) -> Control {
        let (bods, bodse) = if bod_sleep.is_some() { (1 << 7, 1 << 2) } else { (0, 0) };
        let bod_wake_up = bod_sleep.unwrap_or(BodWakeUp::Fixed);
        Control {
            pud: 1 << 6,
            bods,
            bodse,
            has_bodcr: false,
            bod_wake_up,
            has_ivsel: false,
            has_ccp: false,
            se: 1 << 5,
            sm: [1 << 3, 1 << 4],
            // DS40002269A table 7-2.
            modes: [Mode::Idle, Mode::AdcNoiseReduction, Mode::PowerDown, Mode::Standby],
            sm2: 0,
            isc: 0b11,
            reset_flags: MCUSR_FLAGS,
        }
    }

    /// The MCUCR of the ATtiny13A, whose BODS and BODSE are in BODCR:
    /// DS40002307A sections 7.5.1, 7.5.2, 9.3.1 and 10.4.1.
    pub fn attiny_with_bodcr() -> Control {
        let (bods, bodse) = (1 << 1, 1 << 0);
        Control { bods, bodse, has_bodcr: true, ..Control::attiny(None) }
    }

    /// The MCUCR of the ATtiny441 and 841, which has neither PUD, as PUEx have
    /// the pull-ups, nor BODS: doc8495H section 7.4.1.
    ///
    /// Table 4-1 names it among the registers that CCP protects. The section on
    /// MCUCR does not, nor do those on the sleep modes and on INT0 ask for the
    /// signature first. The model has it written without.
    // TODO: measure on hardware whether CCP protects MCUCR.
    pub fn attiny_with_ccp() -> Control {
        Control { pud: 0, has_ccp: true, ..Control::attiny(None) }
    }

    /// The MCUCR of the ATtiny1634, which has the sleep mode a bit higher or
    /// two: doc8303H sections 7.4.1 and 9.3.1. CCP does not protect it (table
    /// 4-1).
    pub fn attiny1634() -> Control {
        Control { se: 1 << 4, sm: [1 << 5, 1 << 6], ..Control::attiny_with_ccp() }
    }

    /// The MCUCR of the ATtiny20 and 40, which has BODS without BODSE, as CCP
    /// protects it, and SM2: doc8235F sections 7.5.1 and 9.3.1, and doc8263B
    /// sections 7.5.1 and 9.3.1.
    pub fn attiny20() -> Control {
        Control {
            bods: 1 << 4,
            se: 1 << 0,
            sm: [1 << 1, 1 << 2],
            sm2: 1 << 3,
            isc: 0b11 << 6,
            ..Control::attiny_with_ccp()
        }
    }

    /// The MCUCR of the ATtiny828, which has IVSEL alone: doc8371A section
    /// 9.3.1.
    pub fn attiny828() -> Control {
        Control { pud: 0, has_ccp: true, ..Control::atmega(None) }
    }

    /// The ATtiny10, which has no MCUCR, nor a brown-out detector and its flag:
    /// DS40002060A sections 9.2 and 9.4.3.
    pub fn attiny10() -> Control {
        Control { has_ivsel: false, reset_flags: MCUSR_FLAGS & !MCUSR_BORF, ..Control::attiny828() }
    }

    /// The MCUCR of the ATtiny2313A and 4313, whose BODS and BODSE are in BODCR
    /// too: doc8246B sections 7.5.1, 7.5.3, 9.3.1 and 10.3.1. SM1:0 are apart,
    /// and table 7-2 has two values for power-down mode.
    pub fn attiny2313() -> Control {
        Control {
            pud: 1 << 7,
            sm: [1 << 4, 1 << 6],
            modes: [Mode::Idle, Mode::PowerDown, Mode::Standby, Mode::PowerDown],
            isc: 0b1111,
            ..Control::attiny_with_bodcr()
        }
    }

    /// Whether MCUCR has the sleep mode.
    const fn has_sleep(self) -> bool {
        self.se != 0
    }

    /// The bits that keep what is written to them, and that no function sets
    /// besides.
    const fn plain(self) -> u8 {
        self.se | self.sm[0] | self.sm[1] | self.sm2 | self.isc
    }

    /// The sleep mode of SM1:0 or SM2:0 in `mcucr`, if there is one.
    fn mode(self, mcucr: u8) -> Option<Mode> {
        let [sm0, sm1] = self.sm.map(|bit| usize::from(mcucr & bit != 0));
        let low = sm1 << 1 | sm0;
        if self.sm2 == 0 {
            return Some(self.modes[low]);
        }
        Mode::of(if mcucr & self.sm2 == 0 { 0 } else { SM2 } | low as u32)
    }

    /// Whether CCP protects BODS, which stays set then until the chip wakes or
    /// the program clears it. Elsewhere BODSE does.
    const fn has_protected_bods(self) -> bool {
        self.bods != 0 && self.bodse == 0
    }
}

/// MCU status register, DS40002061B section 11.9.1: which resets have
/// happened since its flags were last cleared. Bits 7:4 read as zero, but for
/// USBRF where the chip has a USB controller.
pub const MCUSR: u16 = 0x54;
/// Power-on Reset Flag: "set if a Power-on Reset occurs", and "reset only by
/// writing a logic zero to the flag".
pub const MCUSR_PORF: u8 = 1 << 0;
/// External Reset Flag: "set if an External Reset occurs". A power-on
/// reset clears it, and so does writing a zero.
pub const MCUSR_EXTRF: u8 = 1 << 1;
/// Brown-out Reset Flag: "set if a Brown-out Reset occurs". A power-on reset
/// clears it, and so does writing a zero.
pub const MCUSR_BORF: u8 = 1 << 2;
/// Watchdog System Reset Flag: "set if a Watchdog System Reset occurs". A
/// power-on reset clears it, and so does writing a zero.
pub const MCUSR_WDRF: u8 = 1 << 3;
/// USB Reset Flag, Atmel-7799E section 10.5.1: "set if a USB Reset occurs", and
/// "reset by a Power-on Reset, or by writing a logic zero to the flag".
///
/// Atmel-7766J section 8.11 gives it the text of JTRF, a reset over JTAG, by
/// mistake.
pub const MCUSR_USBRF: u8 = 1 << 5;
/// The flags of a chip with a brown-out detector: PORF, EXTRF, BORF and WDRF.
const MCUSR_FLAGS: u8 = 0b1111;

/// MCU control register.
pub const MCUCR: u16 = 0x55;
/// BOD Sleep, DS40002061B section 10.11.2: turns off the brown-out detector in
/// the sleep modes that stop the main clock. Other chips have it and BODSE
/// reserved.
///
/// "To disable BOD in relevant sleep modes, both BODS and BODSE must first be
/// set to one. Then, to set the BODS bit, BODS must be set to one and BODSE
/// must be set to zero within four clock cycles." It counts for a SLEEP while
/// it is set.
const MCUCR_BODS: u8 = 1 << 6;
/// BOD Sleep Enable, which reads 1 until those four cycles are over or BODS is
/// set, as in Microchip's core.
const MCUCR_BODSE: u8 = 1 << 5;
/// Cycles for which BODSE stays set after it is written.
const BODSE_CYCLES: u64 = 4;
/// Cycles for which BODS stays set: it "is automatically cleared after three
/// clock cycles". Microchip's core has four.
// TODO: measure on hardware.
const BODS_CYCLES: u64 = 3;
/// How long the chip takes to wake with the brown-out detector off:
/// "approximately 60 µs to ensure that the BOD is working correctly before the
/// MCU continues executing code" (DS40002061B section 10.2).
const BOD_WAKE_UP: Time = Time::from_us(60);
/// Interrupt Vector Select, DS40002061B section 12.5.1: the interrupt vectors
/// are at the start of the boot loader section.
///
/// Changing it takes two writes: one that sets IVCE, then within four cycles
/// one that clears it and gives the new IVSEL. Any other write leaves IVSEL as
/// it is.
///
/// "Interrupts are disabled in the cycle IVCE is set, and they remain disabled
/// until after the instruction following the write to IVSEL. If IVSEL is not
/// written, interrupts remain disabled for four cycles."
const MCUCR_IVSEL: u8 = 1 << 1;
/// Interrupt Vector Change Enable: "cleared by hardware four cycles after it is
/// written or when IVSEL is written".
const MCUCR_IVCE: u8 = 1 << 0;
/// Cycles for which IVCE stays set after it is written.
const IVCE_CYCLES: u64 = 4;
/// Pull-up Disable, DS40002061B section 14.4.1: "When this bit is written to
/// one, the pull-ups in the I/O ports are disabled even if the DDxn and PORTxn
/// Registers are configured to enable the pull-ups".
const MCUCR_PUD: u8 = 1 << 4;
/// JTD, which disables the JTAG interface, on an ATmega: Atmel-7766J section
/// 26.5.1. On the ATmega328P bit 7 is reserved and reads 0 (DS40002061B section
/// 10.11.2).
///
/// Section 26.5.1: "The application software must write this bit to the
/// desired value twice within four cycles to change its value." A write
/// that does not change it starts the four cycles anew.
pub const MCUCR_JTD: u8 = 1 << 7;
/// Cycles after a write to JTD within which the second has to come.
const JTD_CYCLES: u64 = 4;

/// Clock prescaler register.
///
/// Changing the division takes two writes: one that sets only CLKPCE, then
/// within four cycles one that clears it and gives the new CLKPS value.
/// Any other write is ignored, as on the chip.
// TODO: measure on hardware: exactly how long the window after CLKPCE is,
// and at which edge the new frequency starts. The datasheet only says it
// takes between one old plus one new period and one old plus two new ones.
// The model uses the shorter.
pub const CLKPR: u16 = 0x61;
const CLKPR_CLKPCE: u8 = 1 << 7;
const CLKPR_CLKPS: u8 = 0b1111;
/// Cycles for which CLKPCE stays set after it is written.
const CLKPCE_CYCLES: u64 = 4;

/// OSCCAL, the calibration of the RC oscillator: DS40002211A section
/// 10.13.1, DS40002061B section 9.12.1.
///
/// It resets to the calibration byte of the chip's signature row. What another
/// value does is in [`crate::rc`].
pub const OSCCAL: u16 = 0x66;

/// What a chip without a calibration byte faults with, as OSCCAL or the
/// signature row is read.
pub(crate) const NO_CALIBRATION: &str = "a read of the RC oscillator's calibration byte, which the chip was not given \
     (Config::calibration)";

pub struct System {
    /// The clock the fuses select, which a reset returns to.
    clock: SystemClock,
    smcr: u8,
    mcusr: u8,
    /// MCUCR but for IVCE.
    mcucr: u8,
    /// While IVCE is set: the first cycle in which it is clear again.
    ivce_until: Option<u64>,
    /// Frequency of the clock source, before the prescaler.
    source: Rate,
    /// The CLKPS bits of the clock prescaler register.
    clkps: u8,
    /// While CLKPCE is set: the first cycle in which it is clear again.
    clkpce_until: Option<u64>,
    /// The calibration byte of the RC oscillator, if the chip was given one.
    calibration: Option<u8>,
    /// How long the crystal on the board takes to oscillate, where it gives
    /// that.
    crystal_start: Time,
    osccal: Option<u8>,
    /// The RC oscillator that OSCCAL trims.
    rc: Option<RcOscillator>,
    layout: Layout,
    /// What JTD does, on a chip that has it.
    jtd: Option<Jtd>,
    /// The driver on the net that is high while PUD is set, which the ports
    /// follow.
    pud: Option<DriverId>,
    /// The value last written to JTD, and the last cycle in which writing
    /// it again changes JTD to it.
    jtd_written: Option<(bool, u64)>,
    /// The clock on XTAL1, if the fuses select it.
    external: Option<Square>,
    /// The clock switch, on a chip that has one.
    switch: Option<ClockSwitch>,
    /// The drivers of the nets that are high while the clock source that is on
    /// has XTAL1 and XTAL2, where they are port pins and the chip changes its
    /// source while it runs, and whether each is high.
    clocked: [Option<(DriverId, bool)>; 2],
    /// CLKCR, on a chip that has it, on which CCP protects it and CLKPR.
    clkcr: Option<Clkcr>,
    /// CLKCSR and CLKSELR, on a chip that has them.
    clkcsr: Option<Clkcsr>,
    /// The PLL, on a chip that has one, which has a clock switch too.
    pll: Option<Pll>,
    /// The ATtiny85's PLL, on a chip that has one, and the supply's nets.
    fast_pll: Option<(FastPll, Rails)>,
    /// The sleep modes the chip has besides idle.
    modes: Vec<Mode>,
    /// Which bits MCUCR has.
    control: Control,
    /// A register of the external interrupts, where MCUCR has the sense control
    /// of INT0.
    exint: Option<u16>,
    /// While BODSE is set: the first cycle in which it is clear again.
    bodse_until: Option<u64>,
    /// While BODS is set: the first cycle in which it is clear again.
    bods_until: Option<u64>,
    /// The driver on the net that is high while the brown-out detector is
    /// off, if the fuses enable the detector.
    bod_off: Option<DriverId>,
    /// Whether the fuses have the detector off in every sleep mode but idle.
    is_bod_off_in_sleep: bool,
    /// Whether the detector is off for the sleep the chip is in.
    is_bod_off: bool,
    /// The sleep mode that the chip is in, if it stops the main clock.
    stopped_by: Option<Mode>,
    /// The start-up time from power-down that the fuses select.
    start_up: StartUp,
    /// The frequency of the watchdog oscillator, which times a part of it.
    watchdog_hz: u64,
    /// The delay of a reset, in cycles of the clock source and then of the
    /// watchdog oscillator.
    reset_delay: (u64, u64),
    /// The power reduction registers.
    power: Reduction,
}

/// The cycles of the clock source in which the chip wakes from the standby
/// modes: DS40002061B sections 10.7 and 10.8.
const STANDBY_CK: u64 = 6;

/// What JTD does on a chip with a JTAG interface.
#[derive(Clone, Copy, Debug)]
pub struct Jtd {
    /// The driver on the net that is high while the interface is enabled,
    /// if the JTAGEN fuse is programmed. Without it, JTD is a bit that does
    /// nothing.
    pub enabled: Option<DriverId>,
}

impl System {
    /// The registers where a device has them, for the clock the fuses
    /// select, as after the power-on reset that a chip starts with.
    pub(crate) fn placed(clock: SystemClock, layout: Layout) -> Self {
        let SystemClock { source, clkps } = clock;
        let mcusr = MCUSR_PORF;
        System {
            clock,
            smcr: 0,
            mcusr,
            mcucr: 0,
            source,
            clkps,
            clkpce_until: None,
            layout,
            jtd: None,
            pud: None,
            calibration: None,
            crystal_start: Time::ZERO,
            osccal: None,
            rc: None,
            ivce_until: None,
            jtd_written: None,
            external: None,
            switch: None,
            clocked: [None; 2],
            clkcr: None,
            clkcsr: None,
            pll: None,
            fast_pll: None,
            modes: Mode::ATMEGA328P.to_vec(),
            control: Control::atmega(Some(BodWakeUp::Fixed)),
            exint: None,
            bodse_until: None,
            bods_until: None,
            bod_off: None,
            is_bod_off_in_sleep: false,
            is_bod_off: false,
            stopped_by: None,
            start_up: StartUp { ck: 6, time_out: 0, crystal: false },
            watchdog_hz: 128_000,
            reset_delay: (0, 0),
            power: Reduction::default(),
        }
    }

    /// The model of a chip with the sleep modes `modes` besides idle, which
    /// takes `start_up` to wake from power-down with the clock the fuses
    /// select and its watchdog oscillator at `watchdog_hz`.
    pub(crate) fn with_sleep(
        mut self,
        modes: Vec<Mode>,
        start_up: StartUp,
        watchdog_hz: u64,
    ) -> Self {
        (self.modes, self.start_up, self.watchdog_hz) = (modes, start_up, watchdog_hz);
        self
    }

    /// The model of a chip that a reset delays by `cycles`, of the clock source
    /// and then of the watchdog oscillator.
    pub(crate) fn with_reset_delay(mut self, cycles: (u64, u64)) -> Self {
        self.reset_delay = cycles;
        self
    }

    /// The model of a chip whose MCUCR has the bits of `control`. `exint` is
    /// the address of a register of the external interrupts, where MCUCR has
    /// the sense control of INT0.
    pub(crate) fn with_control(mut self, control: Control, exint: Option<u16>) -> Self {
        assert_eq!(
            control.isc != 0,
            exint.is_some(),
            "the sense control is the external interrupts'"
        );
        (self.control, self.exint) = (control, exint);
        self
    }

    /// The model of a chip whose brown-out detector is off while the net of
    /// `driver` is high, if the fuses enable the detector.
    pub(crate) fn with_bod_off(mut self, driver: Option<DriverId>) -> Self {
        self.bod_off = driver;
        self
    }

    /// The model of a chip whose fuses have the brown-out detector off in every
    /// sleep mode but idle, if `is_off`: BODPD, doc8495H table 8-2.
    pub(crate) fn with_bod_off_in_sleep(mut self, is_off: bool) -> Self {
        self.is_bod_off_in_sleep = is_off;
        self
    }

    /// The model of a chip with CLKCR, which starts as `fused` says.
    pub(crate) fn with_clkcr(mut self, kind: clkcr::Kind, fused: Fused) -> Self {
        self.clkcr = Some(Clkcr::new(kind, fused));
        self
    }

    /// The model of a chip with CLKCSR, which starts as `fused` says, with a
    /// watchdog oscillator of `watchdog`.
    pub(crate) fn with_clkcsr(mut self, fused: Fused, watchdog: Rate) -> Self {
        self.clkcsr = Some(Clkcsr::new(fused, watchdog));
        self
    }

    /// The model of a chip that tells the ports with `clocked` whether a clock
    /// source has XTAL1 and XTAL2, which has each now if it says so.
    pub(crate) fn with_clocked(mut self, clocked: [Option<(DriverId, bool)>; 2]) -> Self {
        self.clocked = clocked;
        self
    }

    /// The model of a chip with a clock switch, which starts as `fused`
    /// says.
    pub(crate) fn with_clock_switch(mut self, fused: Fused) -> Self {
        let switch = ClockSwitch::new(fused);
        debug_assert_eq!(switch.source(), self.source, "the fuses select one clock");
        self.switch = Some(switch);
        self
    }

    /// Run from a clock source of `source_hz`, now and after each reset: the
    /// crystal that the chip found as it started, or the clock on XTAL1, which
    /// is `external`. A crystal takes `crystal_start` to oscillate, as it does
    /// again as the oscillator starts in power-down and power-save mode.
    pub(crate) fn run_from(
        &mut self,
        source_hz: u64,
        external: Option<Square>,
        crystal_start: Time,
    ) {
        let source = Rate::from(source_hz);
        self.crystal_start = crystal_start;
        (self.clock.source, self.source) = (source, source);
        self.external = external;
        if let Some(switch) = &mut self.switch {
            *switch = ClockSwitch::new(Fused { source, external, crystal_start, ..switch.fused() });
        }
        if let Some(clkcr) = &mut self.clkcr {
            *clkcr = clkcr.with_fused(Fused { source, external, crystal_start, ..clkcr.fused() });
        }
        if let Some(clkcsr) = &mut self.clkcsr {
            *clkcsr =
                clkcsr.with_fused(Fused { source, external, crystal_start, ..clkcsr.fused() });
        }
    }

    /// The model of a chip with a PLL, after
    /// [`with_clock_switch`](System::with_clock_switch).
    pub(crate) fn with_pll(mut self, kind: pll::Kind) -> Self {
        assert!(self.switch.is_some(), "the PLL runs from the clock switch");
        self.pll = Some(Pll::new(kind));
        self
    }

    /// The model of a chip with the ATtiny85's PLL, whose supply is `rails`.
    pub(crate) fn with_fast_pll(mut self, pll: FastPll, rails: Rails) -> Self {
        self.fast_pll = Some((pll, rails));
        self
    }

    /// The model of a chip with a JTAG interface, which has JTD.
    pub(crate) fn with_jtd(mut self, jtd: Jtd) -> Self {
        self.jtd = Some(jtd);
        self
    }

    /// The model of a chip whose ports follow the net of `driver`, which is
    /// high while PUD is set.
    pub(crate) fn with_pud(mut self, driver: DriverId) -> Self {
        self.pud = Some(driver);
        self
    }

    /// The model of a chip whose RC oscillator has the calibration byte
    /// `calibration`, which OSCCAL resets to.
    pub(crate) fn with_calibration(mut self, calibration: Option<u8>) -> Self {
        (self.calibration, self.osccal) = (calibration, calibration);
        self
    }

    /// Have the power reduction registers stop the clocks they do on the chip.
    pub(crate) fn power_reduce(&mut self, power: Reduction) {
        self.power = power;
    }

    /// Whether the power reduction registers stop the clock that `bit` does.
    pub(crate) fn stops(&self, bit: power::Bit) -> bool {
        self.power.stops(bit)
    }

    /// The model of a chip whose OSCCAL trims `rc`.
    pub(crate) fn with_rc(mut self, rc: RcOscillator) -> Self {
        self.rc = Some(rc);
        self
    }

    /// The registers the model implements, besides [`SMCR_REGISTER`] and the
    /// power reduction registers, of which a chip has one or two. MCUSR's flags
    /// say which resets there were, and CLKPR starts as the CKDIV8 fuse says.
    pub const REGISTERS: [ModelledRegister; 4] = [
        ModelledRegister { name: "MCUSR", bytes: &[MCUSR], reset: None },
        ModelledRegister { name: "MCUCR", bytes: &[MCUCR], reset: Some(0) },
        ModelledRegister { name: "CLKPR", bytes: &[CLKPR], reset: None },
        ModelledRegister { name: "OSCCAL", bytes: &[OSCCAL], reset: None },
    ];

    /// What SLEEP does.
    pub(crate) fn slept(&self) -> Result<Slept, PeripheralFault> {
        let control = self.control;
        let (enabled, mode, reserved) = if control.has_sleep() {
            let what = if control.sm2 == 0 {
                "SLEEP with a reserved sleep mode (MCUCR SM1:0)"
            } else {
                "SLEEP with a reserved sleep mode (MCUCR SM2:0)"
            };
            (self.mcucr & control.se != 0, control.mode(self.mcucr), what)
        } else {
            let what = "SLEEP with a reserved sleep mode (SMCR SM2:0)";
            let mode = Mode::of(u32::from(self.smcr & SMCR_MODE) >> 1);
            (self.smcr & SMCR_SE != 0, mode, what)
        };
        if !enabled {
            return Ok(Slept::Not);
        }
        if mode == Some(Mode::Idle) {
            return Ok(Slept::In(Mode::Idle));
        }
        let mode = mode
            .filter(|mode| self.modes.contains(mode))
            .ok_or(PeripheralFault::Undefined { what: reserved })?;
        // DS40002061B section 10.7: "When the SM2...0 bits are 110 and an
        // external crystal/resonator clock option is selected, the SLEEP
        // instruction makes the MCU enter Standby mode."
        if mode.needs_crystal() && !self.start_up().crystal {
            return Err(PeripheralFault::Undefined {
                what: "a standby mode without a crystal or resonator as the clock source",
            });
        }
        Ok(Slept::In(mode))
    }

    /// The bits of SMCR. A chip without the modes that SM2 selects has it as a
    /// reserved bit, which reads as zero (doc8008H section 7.4.1, doc8371A
    /// section 7.4.1).
    fn smcr_bits(&self) -> u8 {
        let has_sm2 = self.modes.iter().any(|mode| mode.code() & SM2 != 0);
        SMCR_SE | if has_sm2 { SMCR_MODE } else { SMCR_MODE & !((SM2 << 1) as u8) }
    }

    /// The start-up time from power-down with the clock source selected now.
    fn start_up(&self) -> StartUp {
        match (&self.switch, &self.clkcr, &self.clkcsr) {
            (Some(switch), ..) => switch.start_up(),
            (_, Some(clkcr), _) => clkcr.start_up(),
            (.., Some(clkcsr)) => clkcsr.start_up(),
            (None, None, None) => self.start_up,
        }
    }

    /// How long the crystal that the system clock comes from takes to
    /// oscillate.
    fn crystal_start(&self) -> Time {
        match (&self.clkcr, &self.clkcsr) {
            (Some(clkcr), _) => clkcr.crystal_start(),
            (_, Some(clkcsr)) => clkcsr.crystal_start(),
            (None, None) => self.crystal_start,
        }
    }

    /// How long after a request that wakes the chip from `mode` its clocks
    /// run again.
    ///
    /// In power-down and power-save mode the oscillator stops, so a crystal
    /// has to oscillate again before the start-up time counts its cycles. An
    /// ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/sleep.c`)
    /// wakes from them some 370 cycles of its 16 MHz crystal later than the
    /// start-up time of table 10-4 has it.
    ///
    /// The time that the brown-out detector takes passes along with the
    /// clock's own, as the datasheet gives both as the whole. Without the
    /// detector there is nothing to wait for, whatever BODS was.
    pub(crate) fn wake_up_time(&self, mode: Mode) -> Time {
        let start_up = self.start_up();
        let (ck, oscillating) = match mode {
            Mode::Idle | Mode::AdcNoiseReduction | Mode::InstantStandby => (0, Time::ZERO),
            Mode::PowerDown | Mode::PowerSave if start_up.crystal => {
                (start_up.ck, self.crystal_start())
            }
            Mode::PowerDown | Mode::PowerSave => (start_up.ck, Time::ZERO),
            Mode::Standby | Mode::ExtendedStandby => (STANDBY_CK, Time::ZERO),
        };
        let time = |cycles, hz| Time::from_ps(cycles * 1_000_000_000_000 / hz);
        // The time-out is the PLL's, whose chips have no standby mode.
        let time_out = if ck == 0 { 0 } else { start_up.time_out };
        let clock = oscillating + time(ck, self.source.hz) + time(time_out, self.watchdog_hz);
        match self.control.bod_wake_up {
            _ if !self.is_bod_off => clock,
            BodWakeUp::Fixed => clock.max(BOD_WAKE_UP),
            BodWakeUp::AsReset => {
                let (ck, time_out) = self.reset_delay;
                clock + time(ck, self.source.hz) + time(time_out, self.watchdog_hz)
            }
        }
    }

    /// The watchdog hears of WDRF through what the peripherals share.
    fn share_wdrf(&self, cx: &mut BusCx) {
        let wdrf = self.mcusr & MCUSR_WDRF != 0;
        if cx.shared::<Shared>().wdrf != wdrf {
            cx.shared_mut::<Shared>().wdrf = wdrf;
        }
    }

    /// What watches the clock on XTAL1 hears through what the peripherals share
    /// whether the chip uses it.
    fn share_external_clock(&self, cx: &mut BusCx) {
        let used = match (&self.switch, &self.clkcr, &self.clkcsr) {
            (Some(switch), ..) => switch.external(),
            (_, Some(clkcr), _) => clkcr.external(),
            (.., Some(clkcsr)) => clkcsr.external(),
            (None, None, None) => self.external,
        };
        if cx.shared::<Shared>().external_clock != used {
            cx.shared_mut::<Shared>().external_clock = used;
        }
    }

    /// Tell the ports which of XTAL1 and XTAL2 the clock source that is on has.
    fn clocked_drive(&mut self, cx: &mut BusCx) {
        let pins = match (&self.switch, &self.clkcr, &self.clkcsr) {
            (Some(switch), ..) => switch.pins(),
            (_, Some(clkcr), _) => clkcr.pins(),
            (.., Some(clkcsr)) => clkcsr.pins(),
            (None, None, None) => return,
        };
        for (clocked, has_pin) in self.clocked.iter_mut().zip(pins) {
            if let Some((driver, is_high)) = clocked.as_mut().filter(|(_, high)| *high != has_pin) {
                *is_high = has_pin;
                cx.drive(*driver, if has_pin { Drive::High } else { Drive::Low });
            }
        }
    }

    /// The clock on XTAL1 is now `to`, which the system clock goes on with if
    /// it came from there.
    fn external_change(&mut self, to: Square, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let input = |system: &System| {
            let pll = system.pll.as_ref().filter(|pll| pll.enabled())?;
            system.switch.as_ref().map(|switch| pll.input(switch))
        };
        let before = input(self);
        self.external_replace(to);
        if input(self) != before {
            return Err(PeripheralFault::Unmodelled {
                what: "another clock on XTAL1 while the PLL runs from it",
            });
        }
        if let Some(clock) = self.external_selected() {
            // Half a cycle on, so that no edge is skipped or comes twice where
            // the new clock's are a little early or late.
            let at = clock.rise_at_or_after(cx.time() + clock.half_period());
            let at = at.unwrap_or_else(|| cx.time());
            cx.clock_synchronise(cx.cycle + 1, self.divided()?, at, at);
        }
        Ok(())
    }

    /// Have `to` in the place of the clock on XTAL1, wherever that is used.
    fn external_replace(&mut self, to: Square) {
        let rate = Rate::from(to.hz().expect("the watch refuses other clocks"));
        if let Some(external) = &mut self.external {
            *external = to;
        }
        if let Some(switch) = &mut self.switch {
            switch.external_replace(to, rate);
        }
        if let Some(clkcr) = &mut self.clkcr {
            clkcr.external_replace(to, rate);
        }
        if let Some(clkcsr) = &mut self.clkcsr {
            clkcsr.external_replace(to, rate);
        }
        if self.external_selected().is_some() {
            self.source = rate;
        }
    }

    /// The clock on XTAL1 that is the system clock, if it is one.
    fn external_selected(&self) -> Option<Square> {
        if let Some(switch) = &self.switch {
            return switch.external().filter(|_| !switch.selects_rc());
        }
        if self.clkcr.is_none() && self.clkcsr.is_none() {
            return self.external;
        }
        let clkcr = self.clkcr.as_ref().and_then(Clkcr::external_selected);
        clkcr.or_else(|| self.clkcsr.as_ref().and_then(Clkcsr::external_selected))
    }

    /// The USARTs hear through what the peripherals share whether the chip runs
    /// from its RC oscillator.
    fn share_rc_clock(&self, cx: &mut BusCx) {
        let used = self.runs_on_rc();
        if cx.shared::<Shared>().rc_clock != used {
            cx.shared_mut::<Shared>().rc_clock = used;
        }
    }

    /// Write MCUCR's JTD bit: `jtd` is the value written, as part of a
    /// write to MCUCR.
    fn jtd_write(&mut self, jtd: bool, cx: &mut BusCx) {
        let Some(Jtd { enabled }) = self.jtd else { return };
        let cycle = cx.cycle;
        let set = self.mcucr & MCUCR_JTD != 0;
        let again = self.jtd_written.is_some_and(|(value, until)| value == jtd && cycle <= until);
        if jtd != set && again {
            self.mcucr ^= MCUCR_JTD;
            self.jtd_written = None;
            if let Some(driver) = enabled {
                cx.drive(driver, if jtd { Drive::Low } else { Drive::High });
            }
        } else {
            self.jtd_written = Some((jtd, cycle + JTD_CYCLES));
        }
    }

    /// Set or clear MCUCR's PUD bit, and tell the ports.
    fn pud_set(&mut self, pud: bool, cx: &mut BusCx) {
        if pud == (self.mcucr & self.control.pud != 0) {
            return;
        }
        self.mcucr ^= self.control.pud;
        if let Some(driver) = self.pud {
            cx.drive(driver, if pud { Drive::High } else { Drive::Low });
        }
    }

    /// BODS and BODSE as MCUCR or BODCR reads them in the cycle `cycle`.
    fn bods_read(&self, cycle: u64) -> u8 {
        let bit = |until: Option<u64>, bit| {
            if until.is_some_and(|until| cycle < until) { bit } else { 0 }
        };
        bit(self.bodse_until, self.control.bodse) | bit(self.bods_until, self.control.bods)
    }

    /// Write BODS and BODSE: `value` is what is written to MCUCR, or to BODCR
    /// on a chip that has it.
    ///
    /// The datasheet does not say what the writes do that fault. Microchip's
    /// core takes BODSE alone for both bits, and ignores the end of the
    /// sequence or a zero while BODS is set.
    fn bods_write(&mut self, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        let Control { bods, bodse, .. } = self.control;
        if bods == 0 {
            return Ok(());
        }
        let undefined = |[mcucr, bodcr]: [&'static str; 2]| {
            let what = if self.control.has_bodcr { bodcr } else { mcucr };
            Err(PeripheralFault::Undefined { what })
        };
        let armed = self.bodse_until.is_some_and(|until| cycle <= until);
        if self.bods_until.is_some_and(|until| cycle <= until) {
            return undefined([
                "a write of MCUCR while BODS is set",
                "a write of BODCR while BODS is set",
            ]);
        }
        match (value & bods != 0, value & bodse != 0) {
            (_, true) if armed => {
                return undefined([
                    "a write of BODSE while it is set (MCUCR)",
                    "a write of BODSE while it is set (BODCR)",
                ]);
            }
            (false, true) => {
                return undefined([
                    "a write of BODSE without BODS (MCUCR)",
                    "a write of BODSE without BODS (BODCR)",
                ]);
            }
            (true, true) => self.bodse_until = Some(cycle + BODSE_CYCLES),
            (bods, false) => {
                self.bodse_until = None;
                self.bods_until = (bods && armed).then_some(cycle + BODS_CYCLES);
            }
        }
        Ok(())
    }

    /// Write BODS, which CCP protects: `value` is what is written to MCUCR.
    ///
    /// Doc8235F section 7.5.1: to set it, the program writes the signature to
    /// CCP and, "within four instruction cycles", the bit. "The BODS bit is
    /// automatically cleared when the device wakes up. Alternatively the BODS
    /// bit can be cleared by writing logic zero to it. This does not require
    /// protected sequence."
    fn bods_protected_write(&mut self, value: u8, cx: &BusCx) {
        if value & self.control.bods == 0 {
            self.bods_until = None;
        } else if ccp::is_open(cx) {
            self.bods_until = Some(u64::MAX);
        }
    }

    /// Turn the brown-out detector off as the chip goes to sleep in `mode`, if
    /// BODS is set and the mode allows it, and on again as it wakes.
    ///
    /// DS40002061B table 10-1: the modes that stop the main clock do.
    fn bods_follow(&mut self, mode: Option<Mode>, cx: &mut BusCx) {
        let set = self.bods_until.is_some_and(|until| cx.cycle <= until);
        let by_fuse = self.is_bod_off_in_sleep && mode.is_some_and(Mode::stops_io);
        let off = by_fuse || set && mode.is_some_and(Mode::stops_main_clock);
        if let Some(driver) = self.bod_off.filter(|_| off != self.is_bod_off) {
            self.is_bod_off = off;
            cx.drive(driver, if off { Drive::High } else { Drive::Low });
        }
        if mode.is_none() && self.control.has_protected_bods() {
            self.bods_until = None;
        }
    }

    /// Write the sleep mode and the sense control of INT0, where MCUCR has
    /// them: `value` is what is written to MCUCR. The external interrupts hear
    /// of a change of the sense control.
    fn plain_write(&mut self, value: u8, cx: &mut BusCx) {
        let plain = self.control.plain();
        let before = self.mcucr;
        self.mcucr = before & !plain | value & plain;
        let sense = self.mcucr & self.control.isc;
        if let Some(exint) = self.exint.filter(|_| before & self.control.isc != sense) {
            let sense = sense >> self.control.isc.trailing_zeros();
            cx.peripheral_signal(exint.into(), exint::sense(sense));
        }
    }

    /// Write MCUCR's IVSEL and IVCE bits: `value` is what is written to MCUCR.
    /// The CPU hears of them through what the peripherals share.
    fn vector_select_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.control.has_ivsel {
            return Ok(());
        }
        if self.control.has_ccp {
            // Doc8371A section 9.3.1: "Write the required signature to the CCP
            // register" and "Within four instruction cycles, write the desired
            // value to IVSEL". Interrupts wait for CCP, not for IVCE.
            if ccp::is_open(cx) && (value ^ self.mcucr) & MCUCR_IVSEL != 0 {
                self.mcucr ^= MCUCR_IVSEL;
                let in_boot = self.mcucr & MCUCR_IVSEL != 0;
                cx.shared_mut::<Shared>().vectors = Vectors { in_boot, held_until: cx.cycle + 1 };
            }
            return Ok(());
        }
        let cycle = cx.cycle;
        let armed = self.ivce_until.is_some_and(|until| cycle <= until);
        // The first cycle in which IVCE is clear again.
        let clear = if value & MCUCR_IVCE != 0 {
            // An ATmega2560 on an Elegoo Mega 2560 board does not start the
            // four cycles again (`tests/firmware/eeprom.c`). It wrote IVSEL as
            // it was.
            if armed && (value ^ self.mcucr) & MCUCR_IVSEL != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "a change of IVSEL along with IVCE while IVCE is set (MCUCR)",
                });
            }
            if armed {
                return Ok(());
            }
            self.ivce_until = Some(cycle + IVCE_CYCLES);
            cycle + IVCE_CYCLES
        } else if armed {
            self.ivce_until = None;
            self.mcucr = self.mcucr & !MCUCR_IVSEL | value & MCUCR_IVSEL;
            cycle
        } else {
            return Ok(());
        };
        // An interrupt is taken once IVCE was clear for a cycle, as in
        // Microchip's core. After a write of IVSEL that lets one instruction
        // run first, as the datasheet has it.
        let held_until = clear + 1;
        let in_boot = self.mcucr & MCUCR_IVSEL != 0;
        cx.shared_mut::<Shared>().vectors = Vectors { in_boot, held_until };
        Ok(())
    }

    fn clkpr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let cycle = cx.cycle;
        // Doc8495H section 6.6.2: CLKPR has no CLKPCE where there is CCP, and
        // its bit "will always read zero".
        let has_ccp = self.control.has_ccp;
        let armed = self.clkpce_until.is_some_and(|until| cycle <= until);
        let armed = if has_ccp { ccp::is_open(cx) } else { armed };
        if !has_ccp && value == CLKPR_CLKPCE {
            self.clkpce_until = Some(cycle + CLKPCE_CYCLES);
        } else if armed && (has_ccp || value & CLKPR_CLKPCE == 0) {
            let clkps = value & CLKPR_CLKPS;
            if clkps > 8 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved clock prescaler setting (CLKPS)",
                });
            }
            self.clkps = clkps;
            self.clkpce_until = None;
            if cx.shared::<Shared>().clkps != clkps {
                cx.shared_mut::<Shared>().clkps = clkps;
            }
            self.retime(cx)?;
            if let Some((pll, _)) = &mut self.fast_pll {
                pll.prescale(clkps, cx.cycle + 1, cx.clock);
                share_fast_pll(pll, cx);
            }
        }
        Ok(())
    }

    /// Ask the chip to run at the source's frequency divided as CLKPS
    /// says, from the edge after the access.
    fn retime(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // The cycle that starts at the edge of the write is the last one
        // at the old frequency.
        cx.frequency_set(cx.cycle + 1, self.divided()?);
        Ok(())
    }

    /// The source's frequency divided as CLKPS says.
    fn divided(&self) -> Result<Rate, PeripheralFault> {
        let division = 1 << self.clkps;
        // What an RC oscillator is meant to run at is what firmware trims it
        // to.
        if self.osccal != self.calibration && self.runs_on_rc() {
            return Ok(Rate::from((self.source.hz + division / 2) / division));
        }
        if !self.source.nominal_hz.is_multiple_of(division) {
            return Err(PeripheralFault::Unmodelled {
                what: "a prescaled clock that is not a whole number of hertz",
            });
        }
        Ok(self.source.derived(self.source.nominal_hz / division))
    }

    /// Whether the system clock comes from the RC oscillator.
    fn runs_on_rc(&self) -> bool {
        match (&self.switch, &self.clkcr, &self.clkcsr) {
            (Some(switch), ..) => switch.selects_rc(),
            (_, Some(clkcr), _) => clkcr.selects_rc(),
            (.., Some(clkcsr)) => clkcsr.selects_rc(),
            (None, None, None) => self.rc.is_some_and(|rc| rc.is_system_clock),
        }
    }

    /// Trim the RC oscillator, from the edge after the access.
    fn osccal_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
        let value = self.rc.map_or(value, |rc| value & rc.bits);
        if self.osccal == Some(value) {
            return Ok(());
        }
        let (Some(calibration), Some(old)) = (self.calibration, self.osccal) else {
            return unmodelled(
                "a write of OSCCAL on a chip that was given no calibration byte \
                 (Config::calibration)",
            );
        };
        let trimmed = |osccal| self.rc.and_then(|rc| rc.trimmed(calibration, osccal));
        let (Some(before), Some(after)) = (trimmed(old), trimmed(value)) else {
            return unmodelled("a write that changes the RC oscillator's calibration (OSCCAL)");
        };
        let calibrated = self.rc.expect("it is trimmed").rate();
        let runs_on_rc = self.runs_on_rc();
        let shared = cx.shared::<Shared>();
        if !runs_on_rc && (shared.eeprom_busy || shared.flash_busy) {
            return unmodelled(
                "a change of OSCCAL during a write of the EEPROM or the flash, with another \
                 system clock than the RC oscillator",
            );
        }
        let pll_input = |system: &System| {
            let pll = system.pll.as_ref().filter(|pll| pll.enabled());
            pll.zip(system.switch.as_ref()).map(|(pll, switch)| pll.input(switch))
        };
        let input = pll_input(self);
        // Doc2586Q section 6.5.1: "A variation in frequency of more than 2%
        // from one cycle to the next can lead to unpredicatble behavior."
        // DS40002061B section 9.8 has the same for any change of the clock.
        if runs_on_rc && after.hz.abs_diff(before.hz) * 50 > before.hz {
            let (kind, time, by) =
                (FindingKind::ClockStep, cx.time(), "the RC oscillator (OSCCAL)");
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        self.osccal = Some(value);
        let (calibrated_hz, nominal_hz) = (calibrated.hz, calibrated.nominal_hz);
        cx.shared_mut::<Shared>().rc = Trim { calibrated_hz, hz: after.hz, nominal_hz };
        if let Some(switch) = &mut self.switch {
            switch.rc_trim(after);
        }
        if let Some(clkcr) = &mut self.clkcr {
            clkcr.rc_trim(after);
        }
        if let Some(clkcsr) = &mut self.clkcsr {
            clkcsr.rc_trim(after);
        }
        if pll_input(self) != input {
            return unmodelled("a change of OSCCAL while the PLL runs on the RC oscillator");
        }
        if runs_on_rc {
            self.source = match (&self.switch, &self.clkcr, &self.clkcsr) {
                (Some(switch), ..) => switch.source(),
                (_, Some(clkcr), _) => clkcr.source(),
                (.., Some(clkcsr)) => clkcsr.source(),
                (None, None, None) => after.derived(self.clock.source.nominal_hz),
            };
            self.retime(cx)?;
        }
        if let Some((pll, _)) = &mut self.fast_pll {
            pll.trim(after, cx.cycle + 1, cx.clock)?;
            share_fast_pll(pll, cx);
        }
        Ok(())
    }

    /// Write a register of the clock switch, and change to the source it
    /// selects then.
    ///
    /// Section 6.7 of Atmel-7766J does not say how long the switch takes.
    /// The model switches from the edge after the write, as the clock
    /// prescaler does.
    fn switch_write(
        &mut self,
        addr: u16,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let switch =
            self.switch.as_mut().expect("only a chip with a clock switch has its registers");
        let pll = self.pll.as_ref().filter(|pll| pll.enabled());
        let input = pll.map(|pll| pll.input(switch));
        let was_rc = switch.selects_rc();
        switch.write(addr, value, cx.time(), cx.nets)?;
        switch.findings_take().into_iter().for_each(|finding| cx.report(finding));
        // Section 6.10.1 disables the PLL before switching from the clock
        // it runs on, and 6.10.2 enables it after.
        if pll.map(|pll| pll.input(switch)) != input {
            return Err(PeripheralFault::Unmodelled {
                what: "changing the PLL's input while it runs (CLKSEL0, RCCTRL)",
            });
        }
        let source = switch.source();
        let external = switch.external().filter(|_| was_rc && !switch.selects_rc());
        if let Some(external) = external {
            // It has edges of its own, which the CPU's are to fall on.
            self.source = source;
            cx.clock_switch(cx.cycle + 1, self.divided()?, external.from());
        } else if source != self.source {
            self.source = source;
            self.retime(cx)?;
        }
        self.share_external_clock(cx);
        self.clocked_drive(cx);
        Ok(())
    }

    /// Write CLKCR, and change to the source it selects then, from the edge
    /// after the write, as the clock prescaler does.
    fn clkcr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let external = self.external_selected();
        let clkcr = self.clkcr.as_mut().expect("only a chip with CLKCR has the register");
        clkcr.write(value, ccp::is_open(cx), cx)?;
        let (source, needs_ulp) = (clkcr.source(), clkcr.needs_ulp());
        ulp_erratum::clock_note(needs_ulp, cx);
        self.source_change(source, external, cx)
    }

    /// Write CLKCSR or CLKSELR, and change to the source that a command
    /// selects, from the edge after the write.
    fn clkcsr_write(
        &mut self,
        addr: u16,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let external = self.external_selected();
        let clkcsr = self.clkcsr.as_mut().expect("only a chip with CLKCSR has the registers");
        clkcsr.write(addr, value, cx)?;
        let source = clkcsr.source();
        self.source_change(source, external, cx)
    }

    /// Have the system clock come from `source`, if that is another one, from
    /// the edge after the access. `external` is the clock on XTAL1 that it came
    /// from before.
    fn source_change(
        &mut self,
        source: Rate,
        external: Option<Square>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let to = self.external_selected().filter(|&to| Some(to) != external);
        if let Some(to) = to {
            // It has edges of its own, which the CPU's are to fall on.
            self.source = source;
            cx.clock_switch(cx.cycle + 1, self.divided()?, to.from());
        } else if source != self.source {
            self.source = source;
            self.retime(cx)?;
        }
        self.share_external_clock(cx);
        self.clocked_drive(cx);
        Ok(())
    }

    /// Take CLKCR and CLKCSR, `clkcr` and `clkcsr` before the reset, back to
    /// the fuses.
    fn clock_select_reset(&mut self, clkcr: Option<Clkcr>, clkcsr: Option<Clkcsr>, cx: &mut BusCx) {
        self.clkcsr = clkcsr.map(|clkcsr| clkcsr.with_fused(clkcsr.fused()));
        self.clkcr = clkcr.map(|clkcr| clkcr.with_fused(clkcr.fused()));
        if let Some(clkcr) = &self.clkcr {
            ulp_erratum::clock_note(clkcr.needs_ulp(), cx);
        }
    }

    /// The clock switch, which a chip with its registers has.
    fn switch(&mut self) -> &mut ClockSwitch {
        self.switch.as_mut().expect("only a chip with a clock switch has its registers")
    }

    /// The clock that is on XTAL1 now, on a chip that changes its clock while
    /// it runs and whose fuses select that one. `switch` is its clock switch,
    /// if it has that.
    fn external_found(
        &self,
        switch: Option<&ClockSwitch>,
        cx: &BusCx,
    ) -> Result<Option<Square>, PeripheralFault> {
        let fused = match (switch, &self.clkcr, &self.clkcsr) {
            (Some(switch), ..) => switch.fused(),
            (_, Some(clkcr), _) => clkcr.fused(),
            (.., Some(clkcsr)) => clkcsr.fused(),
            (None, None, None) => return Ok(None),
        };
        let Some(input) = fused.xtal1.filter(|_| fused.external.is_some()) else { return Ok(None) };
        let found = xtal1::find(cx.nets, input, fused.clocks.external_max_hz, cx.time())?;
        Ok(found.map(|found| found.clock))
    }

    /// The flags that MCUSR has on the chip.
    fn mcusr_flags(&self, cx: &BusCx) -> u8 {
        let usb = cx.shared::<Shared>().usb.is_present();
        self.control.reset_flags | if usb { MCUSR_USBRF } else { 0 }
    }

    /// MCUSR after a reset by `cause`, or a fault if the chip has none such.
    fn mcusr_after(&self, cause: Reset, cx: &BusCx) -> Result<u8, PeripheralFault> {
        Ok(match cause {
            Reset::PowerOn => MCUSR_PORF,
            Reset::External => self.mcusr | MCUSR_EXTRF,
            Reset::Software => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a software reset, which an AVR cannot have",
                });
            }
            Reset::Watchdog => self.mcusr | MCUSR_WDRF,
            Reset::BrownOut => self.mcusr | MCUSR_BORF,
            Reset::WindowWatchdog => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a window watchdog reset, which an AVR cannot have",
                });
            }
            Reset::OptionBytes => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reset to load option bytes, which an AVR cannot have",
                });
            }
            Reset::Standby | Reset::Shutdown => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a Standby or Shutdown mode, which an AVR does not have",
                });
            }
            Reset::SoftwareBrownout | Reset::SoftwarePowerOn => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a software brownout or power-on reset, which an AVR cannot have",
                });
            }
            Reset::Usb if self.mcusr_flags(cx) & MCUSR_USBRF != 0 => self.mcusr | MCUSR_USBRF,
            _ => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reset by a cause that the chip does not have",
                });
            }
        })
    }
}

impl MemoryMapped for System {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(match self.layout.model(addr as u16) {
            SMCR => self.smcr,
            MCUSR => self.mcusr,
            MCUCR => {
                let bods = if self.control.has_bodcr { 0 } else { self.bods_read(cx.cycle) };
                let ivce = self.ivce_until.is_some_and(|until| cx.cycle < until);
                self.mcucr | bods | if ivce { MCUCR_IVCE } else { 0 }
            }
            BODCR => self.bods_read(cx.cycle),
            CLKPR => {
                let armed = self.clkpce_until.is_some_and(|until| cx.cycle < until);
                self.clkps | if armed { CLKPR_CLKPCE } else { 0 }
            }
            OSCCAL => self.osccal.ok_or(PeripheralFault::Unmodelled { what: NO_CALIBRATION })?,
            addr @ (clock_switch::RCCTRL
            | clock_switch::CLKSEL0
            | clock_switch::CLKSEL1
            | clock_switch::CLKSTA) => self.switch().read(addr, cx.time())?,
            CLKCR => {
                let clkcr = self.clkcr.as_ref().expect("only a chip with CLKCR has the register");
                clkcr.read(cx.time())
            }
            addr @ (CLKCSR | CLKSELR) => {
                let clkcsr = self.clkcsr.as_ref().expect("only a chip with CLKCSR has them");
                clkcsr.read(addr, cx.cycle, cx.time())
            }
            addr @ (power::PRR0 | power::PRR1) => self.power.read(addr),
            pll::PLLCSR if let Some((pll, _)) = &mut self.fast_pll => {
                let (value, early) = pll.read(cx.time());
                if early {
                    cx.report(Finding::undefined_register(cx.time(), fast_pll::LOCKING));
                }
                value
            }
            addr @ (pll::PLLCSR | pll::PLLFRQ) => {
                let pll = self.pll.as_ref().expect("only a chip with a PLL has its registers");
                pll.read(addr, cx.time())
            }
            _ => unreachable!("not a system register: {addr:#x}"),
        }))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        match self.layout.model(addr as u16) {
            SMCR => self.smcr = value & self.smcr_bits(),
            // Section 11.9.1 says how to clear a flag, by writing a zero,
            // and not what writing a one to a clear flag does.
            MCUSR if value & self.mcusr_flags(cx) & !self.mcusr != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "writing a one to a clear reset flag",
                });
            }
            MCUSR => {
                self.mcusr &= value;
                self.share_wdrf(cx);
            }
            MCUCR => {
                if self.control.has_protected_bods() {
                    self.bods_protected_write(value, cx);
                } else if !self.control.has_bodcr {
                    self.bods_write(value, cx.cycle)?;
                }
                self.vector_select_write(value, cx)?;
                self.jtd_write(value & MCUCR_JTD != 0, cx);
                self.pud_set(value & self.control.pud != 0, cx);
                self.plain_write(value, cx);
            }
            BODCR => self.bods_write(value, cx.cycle)?,
            CLKPR => self.clkpr_write(value, cx)?,
            OSCCAL => self.osccal_write(value, cx)?,
            addr @ (clock_switch::RCCTRL
            | clock_switch::CLKSEL0
            | clock_switch::CLKSEL1
            | clock_switch::CLKSTA) => self.switch_write(addr, value, cx)?,
            CLKCR => self.clkcr_write(value, cx)?,
            addr @ (CLKCSR | CLKSELR) => self.clkcsr_write(addr, value, cx)?,
            addr @ (power::PRR0 | power::PRR1) => self.power.write(addr, value, cx)?,
            pll::PLLCSR if let Some((pll, rails)) = &mut self.fast_pll => {
                let vcc = cx.nets.voltage(rails.vcc, rails.gnd);
                pll.write(value, cx.cycle, cx.clock, vcc)?;
                share_fast_pll(pll, cx);
            }
            addr @ (pll::PLLCSR | pll::PLLFRQ) => {
                let switch =
                    self.switch.as_mut().expect("only a chip with a PLL has a clock switch");
                let pll = self.pll.as_mut().expect("only a chip with a PLL has its registers");
                pll.write(addr, value, cx.time(), switch)?;
                share_pll(pll, cx);
            }
            _ => unreachable!("not a system register: {addr:#x}"),
        }
        Ok(())
    }
}

/// Nothing here changes over time except IVCE, BODS, BODSE and CLKPCE, which
/// are worked out from the cycle when they are read.
impl Peripheral for System {
    fn poll(&mut self, cx: &mut BusCx) {
        if cx.shared::<Shared>().external_replaced.is_some()
            && let Some(to) = cx.shared_mut::<Shared>().external_replaced.take()
            && let Err(fault) = self.external_change(to, cx)
        {
            cx.fault(fault);
        }
        // As the chip starts, with the clock that it found.
        self.share_external_clock(cx);
    }

    /// Every sleep mode but idle, which the core does not tell of, stops
    /// clkI/O. See `sleep.rs`.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.share_rc_clock(cx);
        let stops = mode.and_then(Mode::of).filter(|mode| mode.stops_main_clock());
        if let Some(pll) = &mut self.pll {
            let changed = match stops {
                Some(mode) => pll.halt(mode.is_standby(), cx.time())?,
                None => pll.resume(cx.time()),
            };
            if changed {
                if stops.is_some() {
                    cx.report(Finding::clock_stopped(cx.time(), "an enabled PLL"));
                }
                share_pll(pll, cx);
            }
        }
        if let Some((pll, _)) = &mut self.fast_pll {
            if stops.is_some() {
                pll.halt();
            } else {
                pll.resume(cx.cycle, cx.clock);
            }
            share_fast_pll(pll, cx);
        }
        if let Some(mode) = std::mem::replace(&mut self.stopped_by, stops) {
            // The chip runs again the start-up time after the request.
            let woken = cx.time() - self.wake_up_time(mode).min(cx.time());
            if let Some(switch) = &mut self.switch {
                switch.restart(woken, self.crystal_start);
            }
            if let Some(clkcr) = &mut self.clkcr {
                clkcr.restart(woken);
            }
            if let Some(clkcsr) = &mut self.clkcsr {
                clkcsr.restart(woken);
            }
        }
        if let Some(io) = cx.shared::<Shared>().io_clock {
            cx.gate(io, !sleep::stops_io(mode));
        }
        self.bods_follow(mode.and_then(Mode::of), cx);
        Ok(())
    }

    /// The registers as built. DS40002061B section 9.12.2: "The CKDIV8
    /// Fuse determines the initial value of the CLKPS bits." The chip puts
    /// its clock back to match.
    ///
    /// MCUSR keeps its flags, section 11.9.1, and sets the one of the
    /// reset's cause. A power-on reset clears the others.
    ///
    /// JTD is cleared, Atmel-7766J section 26.5.1, which enables the JTAG
    /// interface again if JTAGEN is programmed. The clock switch starts
    /// again as the fuses select, and the PLL disabled.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mcusr = self.mcusr_after(cause, cx)?;
        self.pud_set(false, cx);
        self.bods_follow(None, cx);
        let (pud, bod_off) = (self.pud, self.bod_off);
        let (jtd, switch, pll) = (self.jtd, self.switch.take(), self.pll.as_ref().map(Pll::kind));
        let (external, crystal_start) = (self.external, self.crystal_start);
        let power = std::mem::take(&mut self.power).reset();
        let fast_pll = self.fast_pll.take();
        let clocked = self.clocked;
        let has_select = self.clkcr.is_some() || self.clkcsr.is_some();
        let was_other = switch.as_ref().is_some_and(ClockSwitch::selects_rc)
            || has_select && self.external_selected().is_none();
        // It may have changed while the chip did not use it.
        let replaced = self.external_found(switch.as_ref(), cx)?;
        let (rc, clkcr, clkcsr) = (self.rc, self.clkcr, self.clkcsr);
        let is_bod_off_in_sleep = self.is_bod_off_in_sleep;
        if cx.shared::<Shared>().rc != Trim::default() {
            cx.shared_mut::<Shared>().rc = Trim::default();
        }
        if let Some(Jtd { enabled: Some(driver) }) = jtd
            && self.mcucr & MCUCR_JTD != 0
        {
            cx.drive(driver, Drive::High);
        }
        *self = System::placed(self.clock, self.layout.clone())
            .with_sleep(std::mem::take(&mut self.modes), self.start_up, self.watchdog_hz)
            .with_reset_delay(self.reset_delay)
            .with_control(self.control, self.exint)
            .with_bod_off(bod_off)
            .with_bod_off_in_sleep(is_bod_off_in_sleep)
            .with_calibration(self.calibration);
        self.clock_select_reset(clkcr, clkcsr, cx);
        (self.jtd, self.pud, self.power, self.rc) = (jtd, pud, power, rc);
        self.switch = switch.map(|switch| ClockSwitch::new(switch.fused()));
        self.pll = pll.map(Pll::new);
        if let Some((pll, rails)) = fast_pll {
            let rc = rc.expect("a chip with a PLL has the RC oscillator").rate();
            let pll = pll.reset(rc, self.clkps);
            share_fast_pll(&pll, cx);
            self.fast_pll = Some((pll, rails));
        }
        self.mcusr = mcusr;
        (self.external, self.crystal_start) = (external, crystal_start);
        self.clocked = clocked;
        self.clocked_drive(cx);
        if let Some(to) = replaced.filter(|_| was_other) {
            self.external_replace(to);
        }
        if let Some(external) = self.external.filter(|_| was_other) {
            cx.clock_switch(cx.cycle + 1, self.divided()?, external.from());
        }
        self.share_external_clock(cx);
        self.share_wdrf(cx);
        Ok(())
    }
}

/// Tell Timer/Counter4 and the USB controller, through what the peripherals
/// share, of the clocks that `pll` gives them.
fn share_pll(pll: &Pll, cx: &mut BusCx) {
    let timer_clock = pll.timer_clock();
    if cx.shared::<Shared>().timer_clock != timer_clock {
        cx.shared_mut::<Shared>().timer_clock = timer_clock;
    }
    bus::clock_from_pll(cx, pll.usb_clock());
}

/// Tell the ATtiny85's Timer/Counter1, through what the peripherals share, of
/// the clock that `pll` gives it.
fn share_fast_pll(pll: &FastPll, cx: &mut BusCx) {
    let fast_clock = pll.timer_clock();
    if cx.shared::<Shared>().fast_clock != fast_clock {
        cx.shared_mut::<Shared>().fast_clock = fast_clock;
    }
}

#[cfg(test)]
mod tests;
