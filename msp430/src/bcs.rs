//! The basic clock module+, BCS+. SLAU144K chapter 5.
//!
//! It makes three clocks from three oscillators: MCLK, which the CPU runs
//! on and which is the chip's clock, SMCLK and ACLK, which peripherals
//! count. The oscillators are the DCO, LFXT1 with a 32768 Hz watch crystal,
//! and the VLO. The MSP430G2553 has no XT2, and its LFXT1 has no HF mode
//! (SLAU144K table 5-3, note 1).
//!
//! # The DCO
//!
//! RSELx, DCOx and MODx select the DCO's frequency. Its value at each
//! setting differs from chip to chip, and SLAS735J "DCO Frequency" gives
//! most only as a range, or as a typical value. So the chip is built with
//! fDCO(7,3), the frequency after a PUC, and with the frequency of any
//! other setting that a test cares about, such as those of the calibration
//! constants in segment A: see [`Dco`]. A setting without one of its own
//! takes the typical steps of SLAS735J, SRSEL = 1.35 from one RSELx to the
//! next and SDCO = 1.08 from one DCOx to the next, from fDCO(7,3), so that
//! the settings that firmware passes through on its way to a calibrated
//! one, as in SLAU144K section 5.2.5.2, do not fault. Where SLAS735J gives
//! a range for the setting and the steps lead outside it, the model faults.
//!
//! The modulator mixes fDCO and fDCO+1 over 32 DCOCLK cycles. The model
//! runs the DCO at their average, SLAS735J "DCO Frequency": the error of
//! the effective frequency "is zero every 32 DCOCLK cycles", SLAU144K
//! section 5.2.6, and the model has no error in between. With DCOx = 7,
//! MODx has no effect, section 5.2.5.2.
//!
//! # LFXT1 and the VLO
//!
//! With LFXT1Sx = 00 LFXT1 runs a crystal, which is a part of the board
//! between the nets of XIN and XOUT. Without one, it never oscillates, and
//! neither does it while P2SEL takes P2.6 and P2.7 from XIN and XOUT for the
//! port, as the pin schematics of SLAS735J switch LFXT1 off from its pins
//! then: see [`crate::port`]. Given them again, the crystal starts again. With
//! 10 it is off, and the VLO gives the low-frequency clock, at the frequency a
//! test chooses within SLAS735J's 4 to 20 kHz. LFXT1 or the VLO runs while
//! ACLK needs it, which is unless OSCOFF is set, or while MCLK or SMCLK runs
//! from it, SLAU144K section 5.2.3 and figure 5-3. An oscillator that is
//! switched on starts again: the crystal's edges come after its start-up time.
//!
//! LFXT1 looks for the crystal with [`crystal_circuit`] as it is switched on
//! or given its pins, first at power-on. A circuit that is not a crystal's
//! faults, and so does a crystal outside SLAS735J's frequencies, or one that
//! does not give its start-up time, which neither document has a value for. A
//! change on the board while LFXT1 has the pins is not looked at.
//!
//! LFXT1OF is set while the crystal runs and has not started, or is
//! missing, section 5.2.7. Each time OFIFG is clear then, it is set again,
//! as figure 5-8 has LFXT1OF set it. While OFIFG is set, MCLK runs from the
//! DCO, whatever SELMx selects.
//!
//! # The clocks
//!
//! MCLK is the DCO or the low-frequency oscillator, by SELMx, divided by
//! DIVMx. SMCLK is the DCO or the low-frequency oscillator, by SELS,
//! divided by DIVSx. ACLK is the low-frequency oscillator divided by DIVAx.
//! Its edges are where it rises. While it is LFXT1's crystal, undivided, it
//! is high for the duty cycle that a test chooses within SLAS735J's 30 to
//! 70% "measured at P2.0/ACLK" from each of them, and falls then. SLAS735J
//! gives no duty cycle of the VLO, nor of a divided ACLK, so it has none
//! then.
//! SMCLK and ACLK are in what the peripherals share, as [`Clocks`]. The
//! peripherals that count them hear of the low-power modes themselves: SCG1
//! turns SMCLK off, SLAU144K section 2.3. Each is in a clock domain of its own,
//! which has the edges of the clock it counts and those halfway between them,
//! or MCLK's while it counts neither: see [`Counting`].
//!
//! A switch of MCLK or SMCLK from one source to another, by SELMx or SELS,
//! is "synchronized to avoid critical race conditions", section 5.2.8 and
//! figure 5-9: "The current clock cycle continues until the next rising
//! edge. The clock remains high until the next rising edge of the new clock.
//! The new clock source is selected and continues with a full high period."
//! So the clock has the old one's next edge, and then the new one's after the
//! one it stays high through: see [`Switched`]. The DCO has no phase that a
//! document gives: switched to, it has its edges from the time of the
//! switch. The guide describes the synchronisation at the clocks, after
//! their dividers, so the model has it there. A change of a divider, of the
//! DCO's frequency or of the low-frequency oscillator, and a switch from a
//! clock with no oscillator running, takes effect at the write, as does any
//! change of ACLK, which has no source to switch.
//!
//! A peripheral may count on across a change of SMCLK or ACLK. One that
//! follows a change, as the watchdog and Timer_A do, hears of it as
//! [`CLOCK_CHANGED`]: it counts the cycles before at the old rate and the rest
//! at the new.
//!
//! # BCL12
//!
//! SLAZ440K BCL12: switching RSELx from above 13 to below 12, or from below
//! 12 to above 13, and changing DCOx or MODx with RSELx = 15, can stop the
//! DCO, so they are undefined. The 3-step sequence after a PUC that SLAU144K
//! section 24.2.1 gives for the calibration constants is spared: DCOCTL
//! cleared, then BCSCTL1 loaded by its first write since the PUC, then
//! DCOCTL loaded.
//!
//! # Resets
//!
//! A POR resets every register. A PUC leaves XT2OFF, XTS and DIVAx alone,
//! SLAU144K table 5-1, and the crystal oscillator keeps running, as
//! LFXT1OF is reset only by a POR, figure 5-13.
//!
//! # Not modelled
//!
//! A fault: an external clock on XIN (LFXT1Sx = 11), the external resistor
//! DCOR, which SLAS735J does not give the MSP430G2553, reading LFXT1OF while
//! OSCOFF has turned the crystal off, and a change of SMCLK or ACLK while a
//! peripheral that does not follow one counts it, or while Timer_A captures
//! ACLK. So is a change that no register access makes, such as LFXT1
//! failing, as the module cannot tell the peripherals of it then. LFXT1Sx =
//! 01, which is reserved, and XTS, which
//! the MSP430G2xx3 does not support, are undefined. The supply voltage is
//! not modelled, so neither is its limit on RSELx = 14 and 15 nor on
//! fSYSTEM. XCAPx has no effect, as the crystal runs at its nominal frequency
//! whatever its load.
//!
//! # Waking the DCO
//!
//! In LPM3 and LPM4 the DCO is off. Its wake-up time, tDCO,LPM3/4, is in
//! what the peripherals share, as [`Clocks::dco_wake`], for the CPU and the
//! ADC10's DTC to wait for (see [`crate::chip`] and [`crate::adc10`]).
//! SLAS735J gives it only as typical: 1.5 µs at 1 MHz, and figure 15 plots
//! it against the DCO's frequency for RSELx = 0 to 11 and 12 to 15. The
//! model interpolates the points read off that plot, log-log, which meets
//! the 1.5 µs at 1 MHz. A frequency outside the plotted ones has no
//! wake-up time. SLAU144K table 22-2 allows the DTC 2 µs "to start the
//! DCOCLK", which the plot exceeds below about 0.8 MHz: the data sheet's
//! plot is the more specific, so the model takes it.

// TODO: measure on an MSP430G2553 how soon OFIFG is set again after a write
// clears it while LFXT1OF is set. The model sets it at once. Check too that
// LFXT1OF is set while P2SEL takes XIN and XOUT for the port, which the model
// reads from the "LF off" signal of SLAS735J's pin schematic of P2.6.

use std::mem::discriminant;
use std::ops::RangeInclusive;

use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::chip::oscillator::crystal_circuit;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};
use microsim_core::sim::{Clock, Time};
use microsim_core::units::Ratio;
use microsim_desc::Peripheral as Description;

use crate::reset;
use crate::sfr::{IFG1, Shared, ifg1};

/// The bits of DCOCTL. SLAU144K section 5.3.1.
pub mod dcoctl {
    pub const DCO: u8 = 0xE0;
    pub const MOD: u8 = 0x1F;
}

/// The bits of BCSCTL1. SLAU144K section 5.3.2.
pub mod bcsctl1 {
    pub const XT2OFF: u8 = 0x80;
    pub const XTS: u8 = 0x40;
    pub const DIVA: u8 = 0x30;
    pub const RSEL: u8 = 0x0F;
}

/// The bits of BCSCTL2. SLAU144K section 5.3.3.
pub mod bcsctl2 {
    /// The bit of SELMx that selects LFXT1CLK or VLOCLK, on a chip
    /// without XT2.
    pub const SELM1: u8 = 0x80;
    pub const DIVM: u8 = 0x30;
    pub const SELS: u8 = 0x08;
    pub const DIVS: u8 = 0x06;
    pub const DCOR: u8 = 0x01;
}

/// The bits of BCSCTL3. SLAU144K section 5.3.4.
pub mod bcsctl3 {
    pub const LFXT1S: u8 = 0x30;
    pub const XT2OF: u8 = 0x02;
    pub const LFXT1OF: u8 = 0x01;
}

/// The bits of the low-power mode, SR's bits 7:4 shifted down, see
/// [`crate::chip`].
pub(crate) mod mode {
    pub const CPUOFF: u32 = 0b0001;
    pub const OSCOFF: u32 = 0b0010;
    pub const SCG1: u32 = 0b1000;
}

/// The offsets of the registers from the module's base. SLAU144K table
/// 5-1.
const BCSCTL3: u32 = 0;
const DCOCTL: u32 = 3;
const BCSCTL1: u32 = 4;
const BCSCTL2: u32 = 5;

/// What DCOCTL, BCSCTL1, BCSCTL2 and BCSCTL3 are after a POR, SLAU144K
/// table 5-1, without LFXT1OF, which is worked out.
const RESET: [u8; 4] = [0x60, 0x87, 0x00, 0x04];

/// The bits of BCSCTL1 that only a POR resets. SLAU144K section 5.3.2.
const BCSCTL1_POR_ONLY: u8 = bcsctl1::XT2OFF | bcsctl1::XTS | bcsctl1::DIVA;

/// fDCO(RSELx, DCOx) with MODx = 0 where SLAS735J "DCO Frequency" gives a
/// minimum and a maximum, in Hz.
const RANGES: [(u8, u8, u64, u64); 9] = [
    (0, 0, 60_000, 140_000),
    (0, 3, 70_000, 170_000),
    (6, 3, 540_000, 1_060_000),
    (7, 3, 800_000, 1_500_000),
    (12, 3, 4_300_000, 7_300_000),
    (13, 3, 6_000_000, 9_600_000),
    (14, 3, 8_600_000, 13_900_000),
    (15, 3, 12_000_000, 18_500_000),
    (15, 7, 16_000_000, 26_000_000),
];

/// The typical SRSEL, 1.35, and SDCO, 1.08, as fractions. SLAS735J "DCO
/// Frequency".
const SRSEL: (u128, u128) = (27, 20);
const SDCO: (u128, u128) = (27, 25);

/// The DCO's frequencies, as a chip is built with them.
#[derive(Clone, Debug)]
pub struct Dco {
    /// fDCO(7,3), after a PUC.
    reset: u64,
    /// The settings given a frequency of their own: RSELx, DCOCTL and the
    /// frequency.
    given: Vec<(u8, u8, u64)>,
}

impl Dco {
    /// A DCO that runs at `reset` Hz after a PUC, which is fDCO(7,3).
    pub fn new(reset: u64) -> Result<Dco, String> {
        let dco = Dco { reset, given: Vec::new() };
        dco.check(7, 3, reset)?;
        Ok(dco)
    }

    /// fDCO(7,3).
    pub fn reset_hz(&self) -> u64 {
        self.reset
    }

    /// Run at `hz` with RSELx = `rsel` and DCOCTL = `dcoctl`.
    pub fn give(&mut self, rsel: u8, dcoctl: u8, hz: u64) -> Result<(), String> {
        if rsel > bcsctl1::RSEL {
            return Err(format!("RSELx has four bits, not {rsel:#x}"));
        }
        let dco = dcoctl >> 5;
        if rsel == 7 && dco == 3 && (dcoctl & dcoctl::MOD == 0) {
            if hz == self.reset {
                return Ok(());
            }
            return Err("fDCO(7,3) is the DCO's frequency after a PUC, the parameter of that name"
                .to_owned());
        }
        if dcoctl & dcoctl::MOD == 0 || dco == 7 {
            self.check(rsel, dco, hz)?;
        }
        match self.given.iter().find(|&&(r, d, _)| r == rsel && d == dcoctl) {
            Some(&(_, _, known)) if known != hz => Err(format!(
                "the DCO cannot run at both {known} and {hz} Hz with RSELx = {rsel} and DCOCTL = \
                 {dcoctl:#04x}"
            )),
            Some(_) => Ok(()),
            None => {
                self.given.push((rsel, dcoctl, hz));
                Ok(())
            }
        }
    }

    /// Why SLAS735J rules out `hz` for fDCO(`rsel`, `dco`), if it does.
    fn check(&self, rsel: u8, dco: u8, hz: u64) -> Result<(), String> {
        match RANGES.iter().find(|&&(r, d, _, _)| r == rsel && d == dco) {
            Some(&(_, _, min, max)) if !(min..=max).contains(&hz) => Err(format!(
                "a DCO of {hz} Hz with RSELx = {rsel} and DCOx = {dco}, outside the {min} to \
                 {max} Hz of fDCO({rsel},{dco})"
            )),
            _ => Ok(()),
        }
    }

    /// The frequency with RSELx = `rsel` and DCOCTL = `dcoctl`.
    fn hz(&self, rsel: u8, dcoctl: u8) -> Result<u64, PeripheralFault> {
        if let Some(&(_, _, hz)) = self.given.iter().find(|&&(r, d, _)| r == rsel && d == dcoctl) {
            return Ok(hz);
        }
        let (dco, modulation) = (dcoctl >> 5, u128::from(dcoctl & dcoctl::MOD));
        let low = self.tap(rsel, dco)?;
        if dco == 7 || modulation == 0 {
            return Ok(low);
        }
        let (low, high) = (u128::from(low), u128::from(self.tap(rsel, dco + 1)?));
        let average = 32 * low * high / (modulation * low + (32 - modulation) * high);
        Ok(average as u64)
    }

    /// fDCO(`rsel`, `dco`) with MODx = 0, by the typical steps from
    /// fDCO(7,3).
    fn tap(&self, rsel: u8, dco: u8) -> Result<u64, PeripheralFault> {
        if rsel == 7 && dco == 3 {
            return Ok(self.reset);
        }
        if let Some(&(_, _, hz)) = self.given.iter().find(|&&(r, d, _)| r == rsel && d == dco << 5)
        {
            return Ok(hz);
        }
        let (mut num, mut den) = (u128::from(self.reset), 1u128);
        let mut step = |from: u8, to: u8, (up, down): (u128, u128)| {
            let (n, d) = if to > from { (up, down) } else { (down, up) };
            for _ in 0..from.abs_diff(to) {
                num *= n;
                den *= d;
            }
        };
        step(7, rsel, SRSEL);
        step(3, dco, SDCO);
        let hz = ((num + den / 2) / den) as u64;
        if self.check(rsel, dco, hz).is_err() {
            return Err(PeripheralFault::Unmodelled {
                what: "a DCO setting that the chip was not given a frequency for, where the \
                       typical steps SRSEL and SDCO lead outside SLAS735J's range for it: give \
                       it one with Config::dco_at",
            });
        }
        Ok(hz)
    }
}

/// The DCO settings calibrated in segment A, by frequency. SLAS735J
/// "Calibration Data Stored in Information Memory Segment A".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Calibrated {
    Mhz1,
    Mhz8,
    Mhz12,
    Mhz16,
}

impl Calibrated {
    /// The frequency the setting is calibrated to, in Hz.
    pub fn nominal(self) -> u64 {
        match self {
            Calibrated::Mhz1 => 1_000_000,
            Calibrated::Mhz8 => 8_000_000,
            Calibrated::Mhz12 => 12_000_000,
            Calibrated::Mhz16 => 16_000_000,
        }
    }

    /// The address of CALBC1_xMHZ. CALDCO_xMHZ is at the one below. They
    /// are 9 and 8, 7 and 6, 5 and 4, and 3 and 2 bytes above TAG_DCO_30,
    /// at 010F6h.
    pub fn address(self) -> u32 {
        0x10F6
            + match self {
                Calibrated::Mhz1 => 9,
                Calibrated::Mhz8 => 7,
                Calibrated::Mhz12 => 5,
                Calibrated::Mhz16 => 3,
            }
    }

    /// Why SLAS735J rules out a calibration of BCSCTL1 = `bcsctl1` that
    /// gives `hz`, if it does: the "tolerance overall" of SLAS735J
    /// "Calibrated DCO Frequencies, Tolerance" is ±6 %, and the calibrated
    /// settings "clear all other bits, except XT2OFF which remains set",
    /// SLAU144K section 5.2.5.2.
    pub fn check(self, bcsctl1: u8, hz: u64) -> Result<(), String> {
        let nominal = self.nominal();
        let (min, max) = (nominal / 100 * 94, nominal / 100 * 106);
        if !(min..=max).contains(&hz) {
            return Err(format!(
                "a DCO calibrated to {nominal} Hz that runs at {hz} Hz, outside the ±6 % of \
                 SLAS735J"
            ));
        }
        if bcsctl1 & !bcsctl1::RSEL != bcsctl1::XT2OFF {
            return Err(format!(
                "a CALBC1 of {bcsctl1:#04x}, where a calibrated setting has only RSELx and \
                 XT2OFF set"
            ));
        }
        Ok(())
    }
}

/// The frequencies of a crystal that LFXT1 takes, in Hz: up to fFault,LF's 10
/// kHz it may set the fault flag, and fLFXT1,LF,logic goes up to 50 kHz.
/// SLAS735J "Crystal Oscillator, XT1, Low-Frequency Mode".
const CRYSTAL_HZ: RangeInclusive<u64> = 10_001..=50_000;

/// A clock that peripherals count: edges at `phase` and whole periods of
/// `hz` from it, and none before.
///
/// With `switched` it is the clock a synchronised switch gives from the time of
/// the switch: the old clock's last edge, and then the edges after the one
/// of this clock that the switch waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tick {
    pub hz: u64,
    pub phase: Time,
    pub switched: Option<Switched>,
}

/// The edges of a synchronised switch of clock.
///
/// SLAU144K section 5.2.8 and SLAU445I section 3.2.14: "The current clock
/// cycle continues until the next
/// rising edge. The clock remains high until the next rising edge of the new
/// clock. The new clock source is selected and continues with a full high
/// period."
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Switched {
    /// The old clock's next edge after the switch, its last.
    pub lead: Time,
    /// The new clock's next edge after `lead`, which the clock stays high
    /// through: its edges after it are the clock's.
    pub hold: Time,
}

impl Tick {
    /// A clock of `hz` with its edges from `phase`.
    pub fn new(hz: u64, phase: Time) -> Tick {
        Tick { hz, phase, switched: None }
    }

    /// The clock that a synchronised switch from `old` at `now` gives: the
    /// old one's next edge, and then this one's edges after the next of them.
    pub fn synchronised(self, old: Tick, now: Time) -> Tick {
        let lead = old.nth_after(now, 1);
        let hold = self.nth_after(lead, 1);
        Tick { switched: Some(Switched { lead, hold }), ..self }
    }

    fn clock(self) -> Clock {
        Clock::starting(self.hz, self.phase)
    }

    /// The clock divided by `divider`, from the same phase. A synchronised
    /// clock is not divided.
    pub(crate) fn divided(self, divider: u64) -> Tick {
        debug_assert!(self.switched.is_none(), "a synchronised clock is divided");
        Tick::new(self.hz / divider, self.phase)
    }

    /// The edges of the clock without its synchronisation at or before `time`.
    fn grid_through(self, time: Time) -> u64 {
        if time < self.phase {
            return 0;
        }
        self.clock().edge_at_or_after(time + Time::from_ps(1))
    }

    /// The edges at or before `time`.
    pub fn edges_through(self, time: Time) -> u64 {
        let grid = self.grid_through(time);
        match self.switched {
            None => grid,
            Some(Switched { lead, hold }) => {
                u64::from(lead <= time) + grid - self.grid_through(hold.min(time))
            }
        }
    }

    /// The edges after `from`, up to `to`.
    pub fn edges_between(self, from: Time, to: Time) -> u64 {
        self.edges_through(to) - self.edges_through(from)
    }

    /// The time of the `n`th edge after `from`, counting from 1.
    pub fn nth_after(self, from: Time, n: u64) -> Time {
        let grid = |from: Time, n: u64| self.clock().time_of_edge(self.grid_through(from) + n - 1);
        match self.switched {
            Some(Switched { lead, .. }) if from < lead && n == 1 => lead,
            Some(Switched { lead, hold }) if from < lead => grid(hold, n - 1),
            Some(Switched { hold, .. }) if from < hold => grid(hold, n),
            _ => grid(from, n),
        }
    }

    /// The time `halves` half periods after `from`, which is an edge: an
    /// edge of the clock at twice the frequency, which has this one's edges.
    pub fn halves_after(self, from: Time, halves: u64) -> Time {
        if halves == 0 { from } else { self.doubled().nth_after(from, halves) }
    }

    /// The clock at twice the frequency, from the same phase, whose even
    /// edges are this one's. Synchronised, it has the old clock's last edge,
    /// and then the edges after the one the switch waits for: the first is
    /// where the clock falls after its full high period.
    fn doubled(self) -> Tick {
        Tick { hz: 2 * self.hz, ..self }
    }

    /// The first edge at or after `time`.
    pub fn at_or_after(self, time: Time) -> Time {
        self.nth_after(Time::from_ps(time.as_ps().saturating_sub(1)), 1)
    }

    /// The time the clock falls after its `n`th edge without its
    /// synchronisation, counting from 0, with the clock high for `duty` of each
    /// period from its edge.
    fn fall(self, n: u64, duty: Ratio) -> Time {
        let (rise, next) = (self.clock().time_of_edge(n), self.clock().time_of_edge(n + 1));
        let high = u128::from((next - rise).as_ps()) * u128::from(duty.as_ppm()) / 1_000_000;
        rise + Time::from_ps(high.try_into().expect("within a period"))
    }

    /// The time the clock falls in the cycle that a synchronised switch
    /// stretches: after the full high period from the edge it waits for.
    fn held_fall(self, duty: Ratio) -> Option<(Time, Time)> {
        let Switched { lead, hold } = self.switched?;
        Some((lead, self.fall(self.grid_through(hold) - 1, duty)))
    }

    /// The first time after `from` that the clock falls, high for `duty` of
    /// each period from its edges.
    pub fn fall_after(self, from: Time, duty: Ratio) -> Time {
        if let Some((_, fall)) = self.held_fall(duty).filter(|&(_, fall)| from < fall) {
            return fall;
        }
        let edges = self.grid_through(from);
        match edges.checked_sub(1).map(|last| self.fall(last, duty)) {
            Some(fall) if fall > from => fall,
            _ => self.fall(edges, duty),
        }
    }

    /// Whether the clock is high at `time`: from an edge for `duty` of the
    /// period. Low before its first edge.
    pub fn high_at(self, time: Time, duty: Ratio) -> bool {
        if let Some((lead, _)) = self.held_fall(duty).filter(|&(_, fall)| time < fall) {
            return time >= lead;
        }
        let edges = self.grid_through(time);
        edges.checked_sub(1).is_some_and(|last| time < self.fall(last, duty))
    }
}

/// The clock domain of a peripheral that counts SMCLK or ACLK.
///
/// It follows MCLK, the chip's clock, from power-on and after a reset.
/// While the peripheral counts a clock, the domain has the edges of that
/// clock at twice its frequency, so that whatever the peripheral does at an
/// edge of the clock, or halfway between two, comes then, and not at MCLK's
/// next edge.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Counting {
    /// The clock the domain has the edges of, or `None` for MCLK.
    tick: Option<Tick>,
}

impl Counting {
    /// Whether the domain has MCLK's edges, the chip's.
    pub fn on_chip_clock(&self) -> bool {
        self.tick.is_none()
    }

    /// Switch the domain of the peripheral that `bus` is for to `tick`, or
    /// to MCLK, if that changed, and say whether it did. The switch comes
    /// once the access or poll is over, so a peripheral that waits for its
    /// clock to change is polled again then.
    pub fn follow(&mut self, tick: Option<Tick>, bus: &mut BusCx) -> bool {
        if tick == self.tick {
            return false;
        }
        self.tick = tick;
        let source = match tick.map(Tick::doubled) {
            Some(Tick { hz, phase, switched }) => {
                let lead = switched.map(|switched| switched.lead);
                OscillatorSource::Phased { hz, phase, lead }
            }
            None => OscillatorSource::Chip,
        };
        bus.switch_oscillator(bus.domain(), source);
        true
    }
}

/// The DCO's wake-up time from LPM3 and LPM4 for RSELx = 0 to 11, as
/// frequency in Hz and time in µs, read off SLAS735J figure 15. The point at
/// 1 MHz is the 1.5 µs of the table above it.
const WAKE_LOW_RSEL: [(f64, f64); 4] = [(0.1e6, 12.0), (1.0e6, 1.5), (2.0e6, 0.8), (6.0e6, 0.3)];

/// [`WAKE_LOW_RSEL`] for RSELx = 12 to 15.
const WAKE_HIGH_RSEL: [(f64, f64); 3] = [(5.0e6, 0.8), (10.0e6, 0.48), (20.0e6, 0.38)];

/// The typical wake-up time of the DCO from LPM3 and LPM4 at `hz` with
/// `rsel`, tDCO,LPM3/4, interpolated log-log between the points of SLAS735J
/// figure 15. `None` outside the frequencies the figure plots.
pub fn dco_wake(rsel: u8, hz: u64) -> Option<Time> {
    let points: &[(f64, f64)] = if rsel <= 11 { &WAKE_LOW_RSEL } else { &WAKE_HIGH_RSEL };
    let f = hz as f64;
    let pair = points.windows(2).find(|pair| (pair[0].0..=pair[1].0).contains(&f))?;
    let ((f0, t0), (f1, t1)) = (pair[0], pair[1]);
    let along = (f / f0).ln() / (f1 / f0).ln();
    let us = t0 * (t1 / t0).powf(along);
    Some(Time::from_ps((us * 1e6).round() as u64))
}

/// A clock that the BCS+ gives the peripherals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Line {
    Smclk,
    Aclk,
}

/// SMCLK and ACLK, in what the peripherals share.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Clocks {
    /// SMCLK, unless it has no oscillator, whether or not SCG1 turns it off.
    pub smclk: Option<Tick>,
    /// ACLK, unless it has no oscillator.
    pub aclk: Option<Tick>,
    /// ACLK's duty cycle, high from each edge, while SLAS735J gives it: as
    /// LFXT1's crystal, undivided.
    pub aclk_duty: Option<Ratio>,
    /// MCLK runs from the DCO, not from LFXT1 or the VLO.
    pub mclk_dco: bool,
    /// The DCO's wake-up time from LPM3 and LPM4 at its setting, unless
    /// SLAS735J figure 15 has none: see [`dco_wake`].
    pub dco_wake: Option<Time>,
    /// The peripherals that count a clock, each with the register to signal
    /// a change of it at, [`CLOCK_CHANGED`], if it follows one. A clock
    /// that one without counts may not change.
    counted: Vec<(Line, String, Option<u32>)>,
}

/// The signal that a clock a peripheral counts has changed.
///
/// The clock module signals it to a peripheral that follows a change, see
/// [`Clocks::follow`]. The peripheral takes the clock again, having counted
/// the old one up to the change.
pub const CLOCK_CHANGED: Signal = Signal { number: 0x434c_4b00, data: [0; 2] };

impl Clocks {
    /// As at power-on: MCLK and SMCLK from the DCO at `dco` Hz, and no ACLK
    /// until the BCS+ starts LFXT1.
    pub fn new(dco: u64) -> Clocks {
        let smclk = Some(Tick::new(dco, Time::ZERO));
        let dco_wake = dco_wake(7, dco);
        Clocks { smclk, aclk: None, aclk_duty: None, mclk_dco: true, dco_wake, counted: Vec::new() }
    }

    pub fn get(&self, line: Line) -> Option<Tick> {
        match line {
            Line::Smclk => self.smclk,
            Line::Aclk => self.aclk,
        }
    }

    /// The clock that `who` counts, if any.
    pub fn counted_by(&self, who: &str) -> Option<Line> {
        self.counted.iter().find(|(_, by, _)| by == who).map(|&(line, _, _)| line)
    }

    /// The clock that `who` counts, if any, and if it has an oscillator.
    pub fn counted_tick(&self, who: &str) -> Option<Tick> {
        self.counted_by(who).and_then(|line| self.get(line))
    }

    /// Have `who` count `line`, or nothing, which may not change while it
    /// does.
    pub fn count(&mut self, who: &str, line: Option<Line>) {
        self.counted.retain(|(_, by, _)| by != who);
        if let Some(line) = line {
            self.counted.push((line, who.to_owned(), None));
        }
    }

    /// Have `who` count `line`, or nothing, and follow a change of it,
    /// which the clock module signals at its register `addr`.
    pub fn follow(&mut self, who: &str, line: Option<Line>, addr: u32) {
        self.count(who, line);
        if let Some(counter) = self.counted.iter_mut().find(|(_, by, _)| by == who) {
            counter.2 = Some(addr);
        }
    }

    /// Whether a peripheral counts `line` that does not follow a change, or
    /// any does if `followed` is false.
    fn counted(&self, line: Line, followed: bool) -> bool {
        self.counted
            .iter()
            .any(|&(counted, _, addr)| counted == line && (addr.is_none() || !followed))
    }

    /// The registers to signal a change of SMCLK, `smclk`, or of ACLK,
    /// `aclk`, at. A change faults if a peripheral that counts the clock
    /// does not follow it, or if any counts it and the change cannot be
    /// signalled, `followed` false.
    fn to_tell(
        &self,
        smclk: bool,
        aclk: bool,
        followed: bool,
    ) -> Result<Vec<u32>, PeripheralFault> {
        if smclk && self.counted(Line::Smclk, followed) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of SMCLK while a peripheral counts it",
            });
        }
        if aclk && self.counted(Line::Aclk, followed) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of ACLK, or LFXT1 or the VLO stopping, while a peripheral counts \
                       or captures ACLK",
            });
        }
        let mut followers: Vec<u32> = Vec::new();
        for (line, changed) in [(Line::Smclk, smclk), (Line::Aclk, aclk)] {
            if changed {
                followers.extend(self.followers(line));
            }
        }
        followers.sort_unstable();
        followers.dedup();
        Ok(followers)
    }

    /// The registers to signal a change of `line` at.
    fn followers(&self, line: Line) -> impl Iterator<Item = u32> + '_ {
        self.counted.iter().filter(move |&&(counted, ..)| counted == line).filter_map(|c| c.2)
    }
}

/// What MCLK runs from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mclk {
    /// The DCO, divided, at this frequency.
    Dco(u64),
    /// LFXT1 or the VLO, divided.
    Low(Tick),
}

impl Mclk {
    /// The clock's edges, those of the DCO from `now`, as SMCLK has them.
    fn tick(self, now: Time) -> Tick {
        match self {
            Mclk::Dco(hz) => Tick::new(hz, now),
            Mclk::Low(tick) => tick,
        }
    }
}

/// SMCLK's source, to tell whether it changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SmclkFrom {
    /// The DCO, divided, at this frequency.
    Dco(u64),
    Low(Option<Tick>),
}

/// LFXT1 with XIN and XOUT, while it runs.
#[derive(Clone, Copy, Debug)]
struct Connected {
    /// The crystal's edges, from its start-up time after LFXT1 got the pins
    /// or was switched on. `None` on a board without a crystal.
    crystal: Option<Tick>,
}

/// The BCS+.
#[derive(Clone, Debug)]
pub struct Bcs {
    base: u32,
    dcoctl: u8,
    bcsctl1: u8,
    bcsctl2: u8,
    /// Without LFXT1OF and XT2OF, which are worked out.
    bcsctl3: u8,
    dco: Dco,
    vlo: u64,
    /// LFXT1's duty cycle in LF mode, as measured at ACLK.
    lf_duty: Ratio,
    /// The low-power mode, see [`mode`].
    mode: u32,
    /// LFXT1 is switched on, for a crystal.
    lfxt1_on: bool,
    /// What LFXT1 found on XIN and XOUT, while it runs and P2SEL gives it
    /// them.
    connected: Option<Connected>,
    /// When the VLO was switched on, while it runs.
    vlo_on: Option<Time>,
    mclk: Mclk,
    /// SMCLK's source as the peripherals last heard of it.
    smclk: Option<SmclkFrom>,
    /// How far firmware is through the start-up sequence that BCL12 spares.
    start: Start,
}

/// How far firmware is through the 3-step sequence after a PUC that SLAZ440K
/// BCL12 spares: DCOCTL cleared, BCSCTL1 loaded, DCOCTL loaded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Start {
    /// No write to BCSCTL1 since the PUC, so RSELx is 7.
    Puc,
    /// BCSCTL1 was loaded with DCOCTL clear, so DCOCTL may be loaded once.
    Loaded,
    /// Past the sequence.
    Done,
}

/// Why SLAZ440K BCL12 rules out a switch of RSELx from `from` to `to`, if it
/// does: the DCO may stop for about 20 µs, or for good.
fn bcl12_rsel(from: u8, to: u8) -> Result<(), PeripheralFault> {
    if from > 13 && to < 12 || from < 12 && to > 13 {
        return Err(PeripheralFault::Undefined {
            what: "a switch of RSELx from above 13 to below 12, or from below 12 to above 13, \
                   which can stop the DCO (SLAZ440K BCL12)",
        });
    }
    Ok(())
}

impl Bcs {
    /// The BCS+ of the description, with its oscillators, as at power-on:
    /// the DCO, the VLO at `vlo` Hz, and LFXT1 with `lf_duty`.
    pub fn new(
        description: &Description,
        dco: Dco,
        (vlo, lf_duty): (u64, Ratio),
    ) -> Result<Bcs, String> {
        let Some(base) = description.base else {
            return Err(format!("{} has no base address", description.name));
        };
        let [dcoctl, bcsctl1, bcsctl2, bcsctl3] = RESET;
        Ok(Bcs {
            base,
            dcoctl,
            bcsctl1,
            bcsctl2,
            bcsctl3,
            mclk: Mclk::Dco(dco.reset_hz()),
            dco,
            vlo,
            lf_duty,
            mode: 0,
            lfxt1_on: false,
            connected: None,
            vlo_on: None,
            smclk: None,
            start: Start::Puc,
        })
    }

    /// LFXT1OF at `now`: the crystal oscillator runs, and has no crystal or
    /// has not started.
    fn lfxt1_fault(&self, now: Time) -> bool {
        let crystal = self.connected.and_then(|connected| connected.crystal);
        self.lfxt1_on && crystal.is_none_or(|tick| now < tick.phase)
    }

    /// Look for the crystal on the board between XIN and XOUT, and start it.
    fn connect(cx: &BusCx) -> Result<Connected, PeripheralFault> {
        let circuit = match cx.shared::<Shared>().oscillator {
            Some(pins) => crystal_circuit(cx.nets, pins)?,
            None => None,
        };
        let Some(circuit) = circuit else { return Ok(Connected { crystal: None }) };
        let refused = |what| PeripheralFault::Circuit { part: circuit.component, what };
        let hz = circuit.crystal.frequency.as_hz();
        if !CRYSTAL_HZ.contains(&hz) {
            return Err(refused("a crystal outside the 10 to 50 kHz of SLAS735J's LF mode"));
        }
        // "Low-frequency crystals often require hundreds of milliseconds to
        // start up, depending on the crystal", SLAU144K section 5.2.3.
        let Some(start_up) = circuit.crystal.start_up else {
            return Err(refused("a crystal for LFXT1 that does not give its start-up time"));
        };
        Ok(Connected { crystal: Some(Tick::new(hz, cx.time() + start_up)) })
    }

    /// The DCO's frequency as the registers set it.
    fn dco_hz(&self) -> Result<u64, PeripheralFault> {
        self.dco.hz(self.bcsctl1 & bcsctl1::RSEL, self.dcoctl)
    }

    /// Tell the peripherals whether MCLK runs from the DCO, and the DCO's
    /// wake-up time from LPM3 and LPM4.
    fn publish_dco(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mclk_dco = matches!(self.mclk, Mclk::Dco(_));
        let wake = dco_wake(self.bcsctl1 & bcsctl1::RSEL, self.dco_hz()?);
        let clocks = &cx.shared::<Shared>().clocks;
        if (clocks.mclk_dco, clocks.dco_wake) != (mclk_dco, wake) {
            let clocks = &mut cx.shared_mut::<Shared>().clocks;
            (clocks.mclk_dco, clocks.dco_wake) = (mclk_dco, wake);
        }
        Ok(())
    }

    /// Switch the oscillators on and off, set OFIFG for a fault, and give
    /// the clocks, as the registers and the low-power mode select them.
    /// `fresh` gives the peripherals SMCLK and ACLK even if they have not
    /// changed, as after a reset.
    /// A peripheral that counts a clock that changes and follows a change is
    /// signalled, unless this is a poll, `polled`, which cannot signal: then
    /// the change faults, as for one that does not follow.
    fn update(&mut self, cx: &mut BusCx, fresh: bool, polled: bool) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let mclk_low = self.bcsctl2 & bcsctl2::SELM1 != 0;
        let smclk_low = self.bcsctl2 & bcsctl2::SELS != 0;
        let requested = self.mode & mode::OSCOFF == 0
            || mclk_low && self.mode & mode::CPUOFF == 0
            || smclk_low && self.mode & mode::SCG1 == 0;
        let lfxt1s = (self.bcsctl3 & bcsctl3::LFXT1S) >> 4;
        self.lfxt1_on = requested && lfxt1s == 0;
        self.connected = match (self.connected, self.lfxt1_on && cx.shared::<Shared>().xin) {
            (Some(connected), true) => Some(connected),
            (None, true) => Some(Bcs::connect(cx)?),
            (_, false) => None,
        };
        self.vlo_on = match requested && lfxt1s == 2 {
            true => self.vlo_on.or(Some(now)),
            false => None,
        };
        let low = match (self.connected, self.vlo_on) {
            (Some(connected), _) => connected.crystal,
            (_, Some(on)) => Some(Tick::new(self.vlo, on)),
            _ => None,
        };

        if self.lfxt1_fault(now) && cx.shared::<Shared>().sfr[IFG1] & ifg1::OFIFG == 0 {
            cx.shared_mut::<Shared>().sfr[IFG1] |= ifg1::OFIFG;
        }
        let fault = cx.shared::<Shared>().sfr[IFG1] & ifg1::OFIFG != 0;

        let divider = |bits: u8, shift: u32| 1u64 << ((bits >> shift) & 3);
        let divm = divider(self.bcsctl2 & bcsctl2::DIVM, 4);
        let mclk = match low {
            Some(low) if mclk_low && !fault => Mclk::Low(low.divided(divm)),
            // A stopped low-frequency oscillator stops MCLK only while
            // CPUOFF is set, so MCLK is left as it is.
            None if mclk_low && !fault => self.mclk,
            _ => Mclk::Dco(self.dco_hz()? / divm),
        };
        self.give_mclk(mclk, fresh, cx);

        let divs = divider(self.bcsctl2 & bcsctl2::DIVS, 1);
        let smclk_from = match smclk_low {
            true => SmclkFrom::Low(low.map(|low| low.divided(divs))),
            false => SmclkFrom::Dco(self.dco_hz()? / divs),
        };
        let diva = divider(self.bcsctl1 & bcsctl1::DIVA, 4);
        let aclk = low.map(|low| low.divided(diva));
        // SLAS735J gives the duty cycle of LFXT1 in LF mode, measured at
        // ACLK, and none of the VLO's or of a divided ACLK.
        let crystal = self.connected.is_some_and(|connected| connected.crystal.is_some());
        let aclk_duty = (crystal && diva == 1).then_some(self.lf_duty);

        let clocks = &cx.shared::<Shared>().clocks;
        let smclk = match smclk_from {
            _ if !fresh && self.smclk == Some(smclk_from) => clocks.smclk,
            SmclkFrom::Dco(hz) => Some(Tick::new(hz, now)),
            SmclkFrom::Low(tick) => tick,
        };
        // SLAU144K section 5.2.8: a switch of source keeps the old clock to its
        // next edge, and then holds it to an edge of the new one. A clock with
        // no oscillator running has no edge to wait for.
        let switched =
            !fresh && self.smclk.is_some_and(|old| discriminant(&old) != discriminant(&smclk_from));
        let smclk = match (smclk, clocks.smclk) {
            (Some(new), Some(old)) if switched => Some(new.synchronised(old, now)),
            _ => smclk,
        };
        let changed = |line, tick| fresh || clocks.get(line) != tick;
        let duty_changed = clocks.aclk_duty != aclk_duty;
        let (smclk_changed, aclk_changed) =
            (changed(Line::Smclk, smclk), changed(Line::Aclk, aclk));
        let followers = clocks.to_tell(smclk_changed, aclk_changed, !polled)?;
        self.smclk = Some(smclk_from);
        self.publish_dco(cx)?;
        if smclk_changed || aclk_changed || duty_changed {
            let clocks = &mut cx.shared_mut::<Shared>().clocks;
            clocks.smclk = smclk;
            clocks.aclk = aclk;
            clocks.aclk_duty = aclk_duty;
        }
        for addr in followers {
            cx.signal_peripheral(addr, CLOCK_CHANGED);
        }
        Ok(())
    }

    /// Give the chip `mclk`, if it changed. SLAU144K section 5.2.8: after a
    /// switch of its source, the cycle that ends at the old clock's next edge
    /// is the last, and the next ends at the edge after the one of the new
    /// clock that MCLK stays high through.
    fn give_mclk(&mut self, mclk: Mclk, fresh: bool, cx: &mut BusCx) {
        if mclk == self.mclk {
            return;
        }
        let switched = !fresh && discriminant(&mclk) != discriminant(&self.mclk);
        self.mclk = mclk;
        match mclk {
            _ if switched => {
                let new = mclk.tick(cx.time());
                let hold = new.nth_after(cx.clock.time_of_edge(cx.cycle + 1), 1);
                cx.synchronise_clock(cx.cycle + 2, new.hz, new.phase, new.nth_after(hold, 1));
            }
            Mclk::Dco(hz) => cx.set_frequency(cx.cycle, hz),
            Mclk::Low(tick) => cx.switch_clock(cx.cycle, tick.hz, tick.phase),
        }
    }

    /// The register at `addr`, if the access may be made.
    fn offset(&self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Undefined {
                what: "a word access to the basic clock module's byte registers",
            });
        }
        match addr.wrapping_sub(self.base) {
            offset @ (BCSCTL3 | DCOCTL | BCSCTL1 | BCSCTL2) => Ok(offset),
            _ => Err(PeripheralFault::BadDataAddress { addr }),
        }
    }
}

impl MemoryMapped for Bcs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match self.offset(addr, size)? {
            DCOCTL => self.dcoctl,
            BCSCTL1 => self.bcsctl1,
            BCSCTL2 => self.bcsctl2,
            _ => {
                if self.bcsctl3 & bcsctl3::LFXT1S == 0 && !self.lfxt1_on {
                    return Err(PeripheralFault::Unmodelled {
                        what: "LFXT1OF while OSCOFF has turned LFXT1 off",
                    });
                }
                self.bcsctl3 | u8::from(self.lfxt1_fault(cx.time()))
            }
        };
        Ok(u32::from(value))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        match self.offset(addr, size)? {
            DCOCTL => {
                let changed = (self.dcoctl ^ value) & (dcoctl::DCO | dcoctl::MOD) != 0;
                if self.start == Start::Loaded {
                    self.start = Start::Done;
                } else if changed && self.bcsctl1 & bcsctl1::RSEL == bcsctl1::RSEL {
                    return Err(PeripheralFault::Undefined {
                        what: "a change of DCOx or MODx with RSELx = 15, which can stop the DCO \
                               (SLAZ440K BCL12)",
                    });
                }
                self.dcoctl = value;
            }
            BCSCTL1 if value & bcsctl1::XTS != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "XTS, LFXT1's HF mode, which SLAU144K table 5-3 says the MSP430G2xx \
                           does not support",
                });
            }
            BCSCTL1 => {
                if self.start == Start::Puc && self.dcoctl == 0 {
                    self.start = Start::Loaded;
                } else {
                    bcl12_rsel(self.bcsctl1 & bcsctl1::RSEL, value & bcsctl1::RSEL)?;
                    self.start = Start::Done;
                }
                self.bcsctl1 = value;
            }
            BCSCTL2 if value & bcsctl2::DCOR != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "DCOR, the DCO's external resistor, which SLAS735J does not give the \
                           chip",
                });
            }
            BCSCTL2 => self.bcsctl2 = value,
            _ => match (value & bcsctl3::LFXT1S) >> 4 {
                1 => {
                    return Err(PeripheralFault::Undefined {
                        what: "LFXT1Sx = 01, which SLAU144K table 5-5 reserves",
                    });
                }
                3 => {
                    return Err(PeripheralFault::Unmodelled {
                        what: "an external clock on XIN, LFXT1Sx = 11",
                    });
                }
                _ => self.bcsctl3 = value & !(bcsctl3::XT2OF | bcsctl3::LFXT1OF),
            },
        }
        self.update(cx, false, false)
    }
}

impl Peripheral for Bcs {
    /// Follow OFIFG, which firmware clears in IFG1.
    fn poll(&mut self, cx: &mut BusCx) {
        if let Err(fault) = self.update(cx, false, true) {
            cx.fault(fault);
        }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.mode = mode.unwrap_or(0);
        self.update(cx, false, false)
    }

    /// The chip has put its clock back to fDCO(7,3).
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let [dcoctl, bcsctl1, bcsctl2, bcsctl3] = RESET;
        if reset::por(cause) {
            self.bcsctl1 = bcsctl1;
            self.connected = None;
        } else {
            self.bcsctl1 = self.bcsctl1 & BCSCTL1_POR_ONLY | bcsctl1 & !BCSCTL1_POR_ONLY;
        }
        self.dcoctl = dcoctl;
        self.bcsctl2 = bcsctl2;
        self.bcsctl3 = bcsctl3;
        self.mode = 0;
        self.start = Start::Puc;
        self.vlo_on = None;
        self.mclk = Mclk::Dco(self.dco.reset_hz());
        // P2SEL gives LFXT1 its pins again. If it had not got them, the port
        // says so once it has let go of them, which is not yet.
        cx.shared_mut::<Shared>().xin = self.connected.is_some();
        self.update(cx, true, false)
    }
}

#[cfg(test)]
mod tests;
