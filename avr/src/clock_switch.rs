//! The clock switch of the ATmega16U4/32U4 and the ATmega8U2/16U2/32U2,
//! Atmel-7766J section 6.7 and Atmel-7799E section 8.2.
//!
//! CLKSEL0, CLKSEL1 and CLKSTA start and stop the RC oscillator and the
//! external clock or crystal oscillator, and select one as the CPU's clock.
//! On a chip with RCCTRL, it runs the RC oscillator at 8 or 1 MHz. The
//! sections and tables cited are Atmel-7766J's. Atmel-7799E section 8.11
//! describes the same registers, and its tables 8-3, 8-4, 8-5 and 8-8 give
//! the same frequencies and start-up times.
//!
//! The [`System`](crate::system::System) model holds it, as the clock
//! switch feeds the clock prescaler. It works out which clock source runs
//! and at what frequency, and the system model asks the chip to change.
//!
//! The model does not say when an oscillator stops: it can be started again
//! at once. Nothing on the chip can tell.

use microsim_core::chip::oscillator::{Pins, crystal_circuit};
use microsim_core::sim::net::{InputId, NetId, Nets, Square};
use microsim_core::sim::{Rate, Time};
use microsim_core::{Finding, PeripheralFault};

use crate::fuses::{self, Clocks, Source, StartUp};
use crate::layout::ModelledRegister;
use crate::xtal1;

/// Oscillator control register, section 6.5.2.
pub const RCCTRL: u16 = 0x67;
/// RC Oscillator Frequency Select: the RC oscillator runs at 1 MHz when
/// set, and at 8 MHz when clear.
const RCCTRL_RCFREQ: u8 = 1 << 0;

/// Clock selection register 0, section 6.11.1. The ATmega328P has no clock
/// switch, so the model knows its registers at the ATmega32U4's addresses.
///
/// Bits 7 and 6 are RCSUT, SUT for the RC oscillator. Writing them "will
/// not have any effect because this additional start-up time is only used
/// after a reset".
pub const CLKSEL0: u16 = 0xC5;
/// SUT for the external clock or low power crystal oscillator.
const CLKSEL0_EXSUT: u8 = 0b11 << 4;
/// Enable the RC oscillator.
const CLKSEL0_RCE: u8 = 1 << 3;
/// Enable the external clock or low power crystal oscillator.
const CLKSEL0_EXTE: u8 = 1 << 2;
/// Clock Selector: the external clock or low power crystal oscillator when
/// set, the RC oscillator when clear.
const CLKSEL0_CLKS: u8 = 1 << 0;
/// The bits other than bit 1, which is read-only.
const CLKSEL0_WRITABLE: u8 = !(1 << 1);

/// Clock selection register 1, section 6.11.2.
pub const CLKSEL1: u16 = 0xC6;
/// CKSEL for the RC oscillator, 0010.
const CLKSEL1_RCCKSEL: u8 = 0b0010 << 4;

/// Clock status register, section 6.11.3.
pub const CLKSTA: u16 = 0xC7;
/// RC Oscillator On.
const CLKSTA_RCON: u8 = 1 << 1;
/// External Clock / Low Power Crystal Oscillator On.
const CLKSTA_EXTON: u8 = 1 << 0;

/// The nominal frequency of the RC oscillator with RCFREQ set, section 6.5.2.
///
/// The model has it off by the same factor at both frequencies, as "the OSCCAL
/// value has the same effect on both 8MHz and 1MHz" outputs.
pub const RC_1MHZ_HZ: u64 = 1_000_000;

/// Cycles of the RC oscillator or of an external clock from enabling it to
/// its running: tables 6-8 and 6-9 give 6 CK from power-down.
const START_CK: u64 = 6;

/// What the clock switch starts from after a reset: the clock the fuses
/// select, and what the board has.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fused {
    /// The CKSEL fuses.
    pub cksel: u8,
    /// The SUT fuses.
    pub sut: u8,
    /// The frequency of the clock source they select.
    pub source: Rate,
    /// The frequency of the RC oscillator with RCFREQ clear.
    pub rc: Rate,
    /// The frequency of the ultra low power oscillator as the fuses select it,
    /// on a chip that has it.
    pub ulp: Option<Rate>,
    /// The frequency of the watchdog oscillator, which the 128 kHz source is.
    pub watchdog: Rate,
    pub clocks: Clocks,
    /// The clock on XTAL1, if it is that source.
    pub external: Option<Square>,
    /// What reads XTAL1 as the input of a clock.
    pub xtal1: Option<InputId>,
    /// Where the board has a crystal, if it has one.
    pub xtal: Pins,
    /// How long the crystal takes to oscillate, if it is that source.
    pub crystal_start: Time,
    /// The nets that are high while Timer/Counter0 has XTAL1, on a chip whose
    /// timer can run from it.
    pub timer: [Option<NetId>; 2],
}

impl Fused {
    /// The clock on XTAL1 is now `to`, of `rate`.
    pub fn external_replace(&mut self, to: Square, rate: Rate) {
        if self.external.is_some() {
            (self.external, self.source) = (Some(to), rate);
        }
    }
}

/// The external clock or crystal oscillator, while it is enabled.
#[derive(Clone, Copy, Debug)]
struct Ext {
    /// From when it runs.
    from: Time,
    rate: Rate,
    /// The clock on XTAL1, if it is that.
    external: Option<Square>,
    /// Which of XTAL1 and XTAL2 it has.
    pins: [bool; 2],
}

/// The clock switch's registers and the oscillators it controls.
#[derive(Clone, Debug)]
pub(crate) struct ClockSwitch {
    fused: Fused,
    clksel0: u8,
    clksel1: u8,
    rcctrl: u8,
    /// The frequency of the RC oscillator with RCFREQ clear, as OSCCAL trims
    /// it.
    rc_rate: Rate,
    /// While the RC oscillator is enabled: from when it runs.
    rc: Option<Time>,
    /// Whether the PLL holds the RC oscillator running, whatever RCE says.
    held: bool,
    /// The external clock or crystal oscillator, while it is enabled.
    ext: Option<Ext>,
    /// What the last write found wrong with the board, until it is taken.
    findings: Vec<Finding<()>>,
}

impl ClockSwitch {
    /// The registers the clock switch adds to the system model's. CLKSEL0,
    /// CLKSEL1 and CLKSTA start as the fuses select.
    pub const REGISTERS: [ModelledRegister; 3] = [
        ModelledRegister { name: "CLKSEL0", bytes: &[CLKSEL0], reset: None },
        ModelledRegister { name: "CLKSEL1", bytes: &[CLKSEL1], reset: None },
        ModelledRegister { name: "CLKSTA", bytes: &[CLKSTA], reset: None },
    ];

    /// RCCTRL, which the clock switch adds where the chip has it. Atmel-7799E
    /// chapter 28 has none: there the RC oscillator runs at 8 MHz only.
    pub const RCCTRL: ModelledRegister =
        ModelledRegister { name: "RCCTRL", bytes: &[RCCTRL], reset: Some(0) };

    /// The clock switch after a reset, running the clock the fuses select.
    ///
    /// Section 6.11.1: the SUT fuses are copied into RCSUT if CKSEL selects
    /// the RC oscillator, and into EXSUT if it selects the external clock or
    /// the low power crystal oscillator, and CLKS "is set by hardware if the
    /// External Clock / Low Power Crystal Oscillator is selected". Section
    /// 6.11.2: RCCKSEL is 0010 after a reset, and EXCKSEL "is loaded with
    /// the fuse configuration" if CKSEL selects one of those. The section
    /// does not say how RCE and EXTE start. The model has the selected
    /// source's set, as it runs.
    pub fn new(fused: Fused) -> Self {
        let rc = fused.clocks.sources[usize::from(fused.cksel)] == Source::Rc;
        let (clksel0, clksel1) = if rc {
            (fused.sut << 6 | CLKSEL0_RCE, CLKSEL1_RCCKSEL)
        } else {
            (fused.sut << 4 | CLKSEL0_EXTE | CLKSEL0_CLKS, CLKSEL1_RCCKSEL | fused.cksel)
        };
        ClockSwitch {
            fused,
            clksel0,
            clksel1,
            rcctrl: 0,
            rc_rate: fused.rc,
            rc: rc.then_some(Time::ZERO),
            held: false,
            ext: (!rc).then_some(Ext {
                from: Time::ZERO,
                rate: fused.source,
                external: fused.external,
                pins: fused.clocks.sources[usize::from(fused.cksel)].pins(),
            }),
            findings: Vec::new(),
        }
    }

    /// What the clock switch starts from after a reset.
    pub fn fused(&self) -> Fused {
        self.fused
    }

    /// The frequency of the clock source the switch selects.
    pub fn source(&self) -> Rate {
        match self.ext {
            Some(Ext { rate, .. }) if self.clksel0 & CLKSEL0_CLKS != 0 => rate,
            _ => self.rc(),
        }
    }

    /// The clock on XTAL1, while it is enabled.
    pub fn external(&self) -> Option<Square> {
        self.ext.and_then(|ext| ext.external)
    }

    /// The clock on XTAL1, which is the one the fuses select or the one that is
    /// enabled, is now `to`, of `rate`.
    pub fn external_replace(&mut self, to: Square, rate: Rate) {
        self.fused.external_replace(to, rate);
        if let Some(ext) = self.ext.as_mut().filter(|ext| ext.external.is_some()) {
            (ext.external, ext.rate) = (Some(to), rate);
        }
    }

    /// Which of XTAL1 and XTAL2 the source that is enabled takes from the port.
    /// Atmel-7799E does not say whether it does, or only once it is selected.
    pub fn pins(&self) -> [bool; 2] {
        self.ext.map_or([false; 2], |ext| ext.pins)
    }

    /// Whether the switch selects the RC oscillator.
    pub fn selects_rc(&self) -> bool {
        self.ext.is_none() || self.clksel0 & CLKSEL0_CLKS == 0
    }

    /// The start-up time from power-down with the clock source that the
    /// switch selects.
    pub fn start_up(&self) -> StartUp {
        if self.selects_rc() {
            return StartUp { ck: START_CK, time_out: 0, crystal: false };
        }
        let exsut = (self.clksel0 & CLKSEL0_EXSUT) >> 4;
        fuses::start_up(&self.fused.clocks, self.clksel1 & 0x0F, exsut)
    }

    /// The chip wakes from a sleep mode that stopped the clock sources, by a
    /// request at `woken`, from when they start again. A crystal takes
    /// `crystal` to oscillate before its start-up time.
    ///
    /// The chip waits for the source that the switch selects. The other one, if
    /// it is enabled, runs after its own start-up time from power-down, as
    /// CLKSTA shows. Section 7.3: power-down mode "basically halts all
    /// generated clocks". Section 7.5: standby mode, which needs a crystal, "is
    /// identical to Power-down with the exception that the Oscillator is kept
    /// running", so that the RC oscillator stops. The sections do not name the
    /// source that is not selected.
    // TODO: measure on hardware what CLKSTA reads after the wake.
    pub fn restart(&mut self, woken: Time, crystal: Time) {
        if !self.selects_rc() {
            let rc = woken + start_time(START_CK, self.rc().hz);
            self.rc = self.rc.map(|_| rc);
        } else if let Some(ext) = &mut self.ext {
            let exsut = (self.clksel0 & CLKSEL0_EXSUT) >> 4;
            let start_up = fuses::start_up(&self.fused.clocks, self.clksel1 & 0x0F, exsut);
            let oscillating = if start_up.crystal { crystal } else { Time::ZERO };
            ext.from = woken + oscillating + start_time(start_up.ck, ext.rate.hz);
        }
    }

    /// OSCCAL trims the RC oscillator to `rate`, with RCFREQ clear.
    pub fn rc_trim(&mut self, rate: Rate) {
        self.rc_rate = rate;
    }

    /// The frequency the RC oscillator runs at, as RCFREQ selects.
    pub fn rc(&self) -> Rate {
        let rc = self.rc_rate;
        if self.rcctrl & RCCTRL_RCFREQ != 0 { rc.derived(RC_1MHZ_HZ) } else { rc }
    }

    /// The clock switch works with the RC oscillator, the external clock and
    /// the low power crystal oscillator. Section 6.7: "The Low Frequency
    /// Crystal Oscillator must not be used with this feature." Atmel-7799E
    /// section 8.11 names the external clock and low power oscillator only,
    /// and not the full swing crystal oscillator. With another source
    /// selected, CLKSEL0, CLKSEL1 and CLKSTA are not described, so an access
    /// to them is a fault.
    fn usable(&self) -> Result<(), PeripheralFault> {
        match self.fused.clocks.sources[usize::from(self.fused.cksel)] {
            Source::Rc | Source::External | Source::LowPowerCrystal => Ok(()),
            Source::LowFrequencyCrystal | Source::LowFrequencyCrystalBySut => {
                Err(PeripheralFault::Undefined {
                    what: "the clock switch with the low-frequency crystal oscillator (CLKSEL0)",
                })
            }
            Source::FullSwingCrystal => Err(PeripheralFault::Undefined {
                what: "the clock switch with the full swing crystal oscillator (CLKSEL0)",
            }),
            // No chip has both.
            Source::Crystal => Err(PeripheralFault::Undefined {
                what: "the clock switch with the crystal oscillator (CLKSEL0)",
            }),
            Source::Pll => {
                Err(PeripheralFault::Undefined { what: "the clock switch with the PLL (CLKSEL0)" })
            }
            Source::Rc128k => Err(PeripheralFault::Undefined {
                what: "the clock switch with the 128 kHz oscillator (CLKSEL0)",
            }),
            // Only the ATtiny13A has these, and it has no clock switch.
            Source::Rc9600k | Source::Rc4800k => Err(PeripheralFault::Undefined {
                what: "the clock switch with the 9.6 MHz or 4.8 MHz oscillator (CLKSEL0)",
            }),
            // Only the ATtiny2313A and 4313 have this, and they have none
            // either.
            Source::Rc4m => Err(PeripheralFault::Undefined {
                what: "the clock switch with the 4 MHz oscillator (CLKSEL0)",
            }),
            // The chips with this have CLKCR (`clkcr.rs`).
            Source::Ulp => Err(PeripheralFault::Undefined {
                what: "the clock switch with the ultra low power oscillator (CLKSEL0)",
            }),
            Source::Attiny15 | Source::Reserved => {
                unreachable!("the fuses select no reserved clock source")
            }
        }
    }

    /// Read one of the clock switch's registers at `now`.
    pub fn read(&self, addr: u16, now: Time) -> Result<u8, PeripheralFault> {
        if addr == RCCTRL {
            return Ok(self.rcctrl);
        }
        self.usable()?;
        Ok(match addr {
            CLKSEL0 => self.clksel0,
            CLKSEL1 => self.clksel1,
            CLKSTA => {
                let rcon = self.rc.is_some_and(|from| from <= now);
                let exton = self.ext.is_some_and(|ext| ext.from <= now);
                (if rcon { CLKSTA_RCON } else { 0 }) | if exton { CLKSTA_EXTON } else { 0 }
            }
            _ => unreachable!("not a clock switch register: {addr:#x}"),
        })
    }

    /// Write one of the clock switch's registers at `now`, on a board of
    /// `nets`. The source it selects may change, which
    /// [`ClockSwitch::source`] then gives.
    pub fn write(
        &mut self,
        addr: u16,
        value: u8,
        now: Time,
        nets: &Nets,
    ) -> Result<(), PeripheralFault> {
        match addr {
            RCCTRL => self.rcctrl_write(value),
            CLKSEL0 => {
                self.usable()?;
                self.clksel0_write(value & CLKSEL0_WRITABLE, now, nets)
            }
            // Section 6.11.2: "Modifying this value by firmware before
            // switching to RC oscillator is prohibited because the RC clock
            // will not start."
            CLKSEL1 if value & 0xF0 != CLKSEL1_RCCKSEL => {
                Err(PeripheralFault::Undefined { what: "an RCCKSEL other than 0010 (CLKSEL1)" })
            }
            CLKSEL1 => {
                self.usable()?;
                self.clksel1 = value;
                Ok(())
            }
            // Section 6.11.3: every bit is read-only.
            CLKSTA => self.usable(),
            _ => unreachable!("not a clock switch register: {addr:#x}"),
        }
    }

    /// What the last write found wrong with the board.
    pub fn findings_take(&mut self) -> Vec<Finding<()>> {
        std::mem::take(&mut self.findings)
    }

    /// Section 6.5.2: bits 7 to 1 are reserved, "Do not set these bits".
    /// The section does not say when a new RCFREQ takes effect. The model
    /// changes the frequency at once, as the clock prescaler does.
    fn rcctrl_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & !RCCTRL_RCFREQ != 0 {
            return Err(PeripheralFault::Undefined { what: "setting a reserved bit of RCCTRL" });
        }
        self.rcctrl = value;
        Ok(())
    }

    /// Select a source, then start or stop the oscillators. Section
    /// 6.11.1: "The firmware has to check if the clock is correctly started
    /// before selected it". Selecting one that is not running, or stopping
    /// the one selected, is a fault.
    fn clksel0_write(&mut self, value: u8, now: Time, nets: &Nets) -> Result<(), PeripheralFault> {
        if (value ^ self.clksel0) & CLKSEL0_CLKS != 0 {
            let running = if value & CLKSEL0_CLKS != 0 {
                self.ext.is_some_and(|ext| ext.from <= now)
            } else {
                self.rc.is_some_and(|from| from <= now)
            };
            if !running {
                return Err(PeripheralFault::Undefined {
                    what: "selecting a clock source that is not running (CLKSEL0 CLKS)",
                });
            }
        }
        let ext = match (value & CLKSEL0_EXTE != 0, self.ext) {
            (true, None) => Some(self.start_ext(value, now, nets)?),
            (true, running) => running,
            (false, _) => None,
        };
        let rc = match (value & CLKSEL0_RCE != 0, self.rc) {
            (true, None) => Some(now + start_time(START_CK, self.rc().hz)),
            (true, running) => running,
            (false, _) if self.held => self.rc,
            (false, _) => None,
        };
        let stopped =
            if value & CLKSEL0_CLKS != 0 { ext.is_none() } else { value & CLKSEL0_RCE == 0 };
        if stopped {
            return Err(PeripheralFault::Undefined {
                what: "stopping the clock source the CPU runs on (CLKSEL0)",
            });
        }
        (self.clksel0, self.rc, self.ext) = (value, rc, ext);
        Ok(())
    }

    /// Hold the RC oscillator running for the PLL, or let it go: it then
    /// runs only if RCE is set. Holding it starts it if it was stopped.
    pub fn rc_hold(&mut self, held: bool, now: Time) {
        self.held = held;
        if held && self.rc.is_none() {
            self.rc = Some(now + start_time(START_CK, self.rc().hz));
        } else if !held && self.clksel0 & CLKSEL0_RCE == 0 {
            self.rc = None;
        }
    }

    /// Start the clock that EXCKSEL selects, with the start-up time that it
    /// and EXSUT, from `clksel0`, select. A crystal or an external clock is the
    /// one on the board, by `nets`, as it starts.
    ///
    /// Section 6.11.2: "Only Low Power Crystal Oscillator, Calibrated
    /// Internal RC Oscillator, and External Clock modes are allowed". The
    /// RC oscillator as the external clock is not modelled.
    fn start_ext(&mut self, clksel0: u8, now: Time, nets: &Nets) -> Result<Ext, PeripheralFault> {
        let excksel = self.clksel1 & 0x0F;
        let exsut = (clksel0 & CLKSEL0_EXSUT) >> 4;
        let no_clock = PeripheralFault::Undefined {
            what: "starting a clock that the board does not have (CLKSEL0 EXTE)",
        };
        let mut external = None;
        let (ck, hz) = match self.fused.clocks.sources[usize::from(excksel)] {
            // Table 6-9: SUT 11 is reserved.
            Source::External if exsut == 0b11 => {
                return Err(PeripheralFault::Undefined { what: "a reserved EXSUT, 11 (CLKSEL0)" });
            }
            Source::External => {
                let max = self.fused.clocks.external_max_hz;
                let input = self.fused.xtal1.expect("the chip reads XTAL1");
                let found = xtal1::find(nets, input, max, now)?.ok_or(no_clock)?;
                self.findings.extend(found.finding);
                external = Some(found.clock);
                (START_CK, found.hz)
            }
            // Table 6-4, the start-up time from power-down, by CKSEL0 and
            // SUT.
            Source::LowPowerCrystal => {
                let (low, high) = fuses::low_power_crystal_range(excksel);
                let xtal = self.fused.xtal;
                let circuit = crystal_circuit(nets, xtal)?.ok_or(no_clock)?;
                let hz = circuit.crystal.frequency.as_hz();
                if !(low..=high).contains(&hz) {
                    return Err(PeripheralFault::Circuit {
                        part: circuit.component,
                        what: "a crystal outside the range EXCKSEL selects (CLKSEL1)",
                    });
                }
                self.findings.extend(circuit.missing_capacitors(
                    xtal,
                    now,
                    fuses::LOW_POWER_CRYSTAL,
                ));
                (fuses::start_up(&self.fused.clocks, excksel, exsut).ck, hz)
            }
            Source::Rc => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the RC oscillator as the external clock (CLKSEL1 EXCKSEL)",
                });
            }
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "an EXCKSEL that the clock switch cannot start (CLKSEL1)",
                });
            }
        };
        let pins = self.fused.clocks.sources[usize::from(excksel)].pins();
        Ok(Ext { from: now + start_time(ck, hz), rate: hz.into(), external, pins })
    }
}

/// The time `ck` cycles of a clock of `hz` take, rounded down to the
/// picosecond.
pub(crate) fn start_time(ck: u64, hz: u64) -> Time {
    Time::from_ps(ck * 1_000_000_000_000 / hz)
}

#[cfg(test)]
mod tests;
