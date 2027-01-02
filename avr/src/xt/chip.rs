//! A tinyAVR 0-, 1- or 2-series chip: the core, its memories and its
//! peripherals, built from a [`Description`].
//!
//! # Peripherals
//!
//! Each peripheral of the description is on the bus at its registers. Those of
//! a kind with a model work, and touching any other faults, naming the
//! register. See the modules beside this one for what each does.
//!
//! A write to a register that CCP protects reaches it only while the program
//! has enabled the change, and else "leaves the protected register unchanged"
//! (DS40002204A section 10.3.5).
//!
//! # Interrupts
//!
//! The peripherals request the interrupt of vector n on line n. CPUINT chooses
//! between them, and hears when the core enters a handler and when RETI returns
//! from one. From the cycle in which a flag is set, the instruction in progress
//! ends in one cycle at least, the program counter is pushed in two, and the
//! JMP at the vector takes three, and a RJMP two (table 13-1).
//!
//! # Sleep
//!
//! SLEEP stops the core if SLPCTRL enables it. In standby and power-down mode
//! the main clock stops too, and only the interrupts that table 11-1 lists wake
//! the chip. A wake-up takes six cycles of the clock once that has started,
//! which is five more than the one in which an instruction would end (section
//! 13.3.2.3). With ACTIVE of BOD at 3, the chip waits for the brown-out
//! detector to start too, unless it was on.
//!
//! While the EEPROM is written the clock runs on, and stops once that is over
//! (section 9.3.5).
//!
//! The chip's clock is taken to run on while it sleeps, as only the peripherals
//! see it stop, which the core tells them.
//!
//! Not settled: whether an interrupt request wakes the chip that the core
//! cannot take, as I is clear. That faults, once there is such a request.
// TODO: test on an ATtiny1614 whether it wakes with I clear.
//!
//! # Pins
//!
//! Each pad that the package bonds has a net, named like `PA3`. PA0 is on one
//! net, whether it is the UPDI pin, the RESET pin or one of the port. A low
//! level on the UPDI pin starts a communication, which is not modelled.
//!
//! # Clock and reset
//!
//! The chip starts from the 16/20 MHz oscillator divided by 6 (table 10-1). It
//! stays in reset for tWAKEUP and the time that the fuse SUT adds, from when
//! VDD is above VPOR, after every reset (table 36-6 and section 6.10.4.6). With
//! the fuse CRCSRC it stays there for the check of the flash too, and runs no
//! code if that fails (sections 12.3.2.2 and 27.3.1).

use std::collections::BTreeMap;

use microsim_core::chip::{
    BuildError, Chip, Core, Io, IoAccess, Machine, NoSuchPad, Request, SharedState,
    Step as CoreStep, SupplyPin, Wiring,
};
use microsim_core::finding::FindingKind;
use microsim_core::param::{Param, Parameter, Params};
use microsim_core::part::{Item, SetupError};
use microsim_core::peripheral::task::Async;
use microsim_core::peripheral::{AddressMap, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{Electrical, InputId, NetId, Thresholds};
use microsim_core::sim::{Builder, Measured, Rate, Sim, Time};
use microsim_core::{ComponentFault, ComponentId, Lines, PeripheralFault};
use microsim_desc::{PadDrivers, param_set};

use self::analog::Analog;
use super::bod::{self, Bod};
use super::clkctrl::{self, Clkctrl, Oscillator};
use super::cpu::{self, Access, Cpu, Protection, Step};
use super::cpuint::{self, Cpuint, Interrupt, Level};
use super::crcscan::{self, Crcscan};
use super::description::{Description, Memories, PeripheralDescription, Series};
use super::errata::{Errata, Erratum};
use super::events::EventNets;
use super::fuses::{self, Selected};
use super::identity::{Identity, SERIAL_NUMBER};
pub use super::memory::Memory;
use super::nvmctrl::{self, Nvmctrl};
use super::pins::{Input, Output, Place, Selection, Shared};
use super::port::{self, Role};
use super::slpctrl::{Mode, Slpctrl};
use super::storage::Storage;
use super::unmodelled::Unmodelled;
use super::usart::{self, Usart};
use super::{ccl, evsys, rstctrl, rtc, spi, tca, tcb, tcd, twi, wdt};
use crate::reset;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// What the core reports itself as, in findings.
const BY: &str = "the AVRxt core";

/// What [`Erratum::LostWrite`] has met.
const LOST: &str = "ST or STD to an address below 64 or to SLPCTRL.CTRLA, right after a store to \
                    another, which is lost,";

/// What checks the flash before the program starts.
const CHECK: &str = "the check of the flash before the program starts, which the fuse CRCSRC asks \
                     for and after whose failure the CPU runs no code,";

/// The serial number of a chip whose test chooses none, the same in every chip.
///
/// It is made up: DS40002204A section 6.10.2.2 gives its length and not what is
/// in it.
pub const SERIAL: [u8; SERIAL_NUMBER] = *b"SIM0000000";

/// The nominal frequency of OSCULP32K. DS40002204A section 10.3.4.1.2.
const ULP_HZ: u64 = 32_768;

/// The cycles of OSCULP32K after a reset in which PA0 as a pin of the port
/// drives nothing, and after a power-on reset in which NVMCTRL may block
/// writes. DS40002205A section 6.10.4.5.
const TIME_OUT_CYCLES: u64 = 768;

/// How many more cycles the response to an interrupt takes from sleep, once the
/// clock runs. DS40002204A section 13.3.2.3.
const WAKE_UP_CYCLES: u64 = 5;

/// A tinyAVR chip of the 0-, 1- or 2-series in a simulation.
pub type Mcu = Machine<Processor>;

/// A simulation with a single tinyAVR chip of these series in it.
pub type Standalone = microsim_core::chip::Standalone<Processor>;

/// What a chip is built from: the part, its fuses, its silicon revision and the
/// values of its parameters.
///
/// The fuses start as the chip is shipped. The methods change them by name, as
/// the datasheet has them, with the bits as it writes them:
///
/// ```
/// # use microsim_avr::attiny1614;
/// # use microsim_avr::xt::chip::Config;
/// // The oscillator at 16 MHz, and PA0 as the RESET pin.
/// let config = Config::new(attiny1614::device()).fuse("FREQSEL", 1).fuse("RSTPINCFG", 2);
/// assert_eq!(config.fuse_value("FREQSEL"), 1);
/// ```
///
/// Building a chip whose fuses select what is not modelled fails.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Description,
    /// The fuse bytes, in the order of the description's.
    fuses: Vec<u8>,
    params: Params,
    skip_start_up: bool,
    /// What SYSCFG.REVID reads.
    revision: u8,
    serial: [u8; SERIAL_NUMBER],
    /// The temperature that the ADC's temperature sensor reads, in °C.
    temperature: Option<Measured<f64>>,
    /// The errata that it has, if not those of its revision, for tests.
    errata: Option<Errata>,
}

impl Config {
    /// The part `device` as it is shipped, of its newest silicon revision, with
    /// its parameters as the simulation chooses them.
    pub fn new(device: &'static Description) -> Config {
        let newest = device.revisions.last().expect("a description has revisions");
        Config {
            device,
            fuses: device.fuses.iter().map(|fuse| fuse.shipped as u8).collect(),
            params: Params::default(),
            skip_start_up: false,
            revision: newest.1,
            serial: SERIAL,
            temperature: None,
            errata: None,
        }
    }

    /// Run the first instruction at power-on, without the start-up time, as
    /// hardware never does: for tests that count cycles from power-on, and for
    /// comparisons with simulators that start at once.
    #[must_use]
    pub fn skip_start_up(mut self) -> Config {
        self.skip_start_up = true;
        self
    }

    /// Build the chip as its silicon revision `name`, as SYSCFG.REVID reads,
    /// such as `"B"`. Refused if the description does not list it.
    pub fn revision(mut self, name: &str) -> Result<Config, SetupError> {
        let revisions = &self.device.revisions;
        let Some((_, number)) = revisions.iter().find(|(known, _)| known == name) else {
            let known = revisions.iter().map(|(known, _)| &known[..]);
            return Err(SetupError::unknown(&self.device.name, Item::Revision, name, known));
        };
        self.revision = *number;
        Ok(self)
    }

    /// The errata of the chip's silicon revision. Or why they are not known.
    fn errata(&self) -> Result<Errata, String> {
        if let Some(errata) = self.errata {
            return Ok(errata);
        }
        let mut revisions = self.device.revisions.iter();
        let found = revisions.find(|(_, number)| *number == self.revision);
        Errata::of(&self.device.chip, &found.expect("it is one of them").0)
    }

    /// Have the chip do as its datasheet says where `erratum` has it not.
    #[cfg(test)]
    pub(crate) fn without(mut self, erratum: Erratum) -> Config {
        self.errata = Some(self.errata().unwrap().without(erratum));
        self
    }

    /// Have the chip have `erratum` too.
    #[cfg(test)]
    pub(crate) fn with(mut self, erratum: Erratum) -> Config {
        self.errata = Some(self.errata().unwrap().with(erratum));
        self
    }

    /// Set the chip's serial number to `id`, the bytes SERNUM0 to SERNUM9 of
    /// the signature row. Without it the chip has [`SERIAL`]. Refused if `id`
    /// is not ten bytes long.
    pub fn unique_id(mut self, id: &[u8]) -> Result<Config, SetupError> {
        self.serial = id.try_into().map_err(|_| SetupError::Bytes {
            part: Some(self.device.name.clone()),
            item: Item::UniqueId,
            bytes: SERIAL_NUMBER,
            given: id.len(),
        })?;
        Ok(self)
    }

    /// The temperature that the ADC's temperature sensor reads, in °C, its
    /// errors included. It is one value for the whole run, or a
    /// [`Quantity`](microsim_core::sim::Quantity) that changes. Without it,
    /// converting the sensor faults.
    ///
    /// Firmware gets it back with the calibration in SIGROW.TEMPSENSE0 and
    /// TEMPSENSE1, which is the same in every chip.
    #[must_use]
    pub fn temperature(mut self, celsius: impl Into<Measured<f64>>) -> Config {
        self.temperature = Some(celsius.into());
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as
    /// `"tWAKEUP"`, to one of the datasheet's values or to a value of its own
    /// within the datasheet's limits. See [`microsim_core::param`].
    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.param_set(symbol, &value, false)
    }

    /// Set the parameter `symbol` as [`Config::param`] does, but to a value
    /// outside the datasheet's limits too, as of a chip out of its
    /// specification.
    pub fn param_force(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.param_set(symbol, &value, true)
    }

    /// Choose which of its datasheet's values each parameter takes that is not
    /// set by itself, in place of the simulation's choice.
    #[must_use]
    pub fn params(mut self, param: Param) -> Config {
        self.params.all(param);
        self
    }

    fn param_set(
        mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<Config, SetupError> {
        let device = self.device;
        let pads: Vec<_> = device.pads.iter().map(|pad| pad.name.clone()).collect();
        param_set(&device.chip, &device.parameters, &pads, &mut self.params, symbol, value, force)?;
        Ok(self)
    }

    /// Set the fuse `name`, such as `"SUT"`, or the whole fuse byte `name`,
    /// such as `"SYSCFG1"`, to `value`.
    ///
    /// # Panics
    ///
    /// If the chip has no such fuse, or the value does not fit in it.
    /// [`Config::fuse_set`] returns an error instead.
    #[must_use]
    #[track_caller]
    pub fn fuse(mut self, name: &str, value: u8) -> Config {
        if let Err(why) = self.fuse_set(name, value.into()) {
            panic!("{why}");
        }
        self
    }

    /// Set the fuse `name` to `value`, as [`Config::fuse`] does, or say why
    /// not.
    pub fn fuse_set(&mut self, name: &str, value: u32) -> Result<(), SetupError> {
        let device = self.device;
        let Some((index, field)) = fuses::place(device, name) else {
            let bytes = device.fuses.iter().map(|byte| &byte.name[..]);
            let fields = device.fuses.iter().flat_map(|byte| &byte.fields);
            let known = bytes.chain(fields.map(|field| &field.name[..]));
            return Err(SetupError::unknown(&device.name, Item::Fuse, name, known));
        };
        let (mask, bits) = (field.mask(), field.width);
        if value >> bits != 0 {
            return Err(SetupError::Bits { item: Item::Fuse, name: name.to_owned(), bits, value });
        }
        self.fuses[index] = (u32::from(self.fuses[index]) & !mask | value << field.bit) as u8;
        Ok(())
    }

    /// The value of the fuse `name`, such as `"SUT"`, or of the fuse byte
    /// `name`.
    ///
    /// # Panics
    ///
    /// If the chip has no such fuse.
    #[track_caller]
    pub fn fuse_value(&self, name: &str) -> u8 {
        let Some((index, field)) = fuses::place(self.device, name) else {
            panic!("the {} has no fuse {name}", self.device.name);
        };
        ((u32::from(self.fuses[index]) & field.mask()) >> field.bit) as u8
    }
}

impl From<&'static Description> for Config {
    fn from(device: &'static Description) -> Config {
        Config::new(device)
    }
}

/// What the chip's parameters come to.
struct Values {
    osc20m: Oscillator,
    osculp32k: Oscillator,
    /// tWAKEUP.
    wake_up: Time,
    /// tRST.
    shortest_reset: Time,
    /// VPOR for the fall and the rise of VDD, in volts.
    power_on: [f64; 2],
    /// The brown-out detector's level, if it is enabled.
    detector: Option<reset::Levels>,
    /// The voltage monitor's levels in volts, by VLMLVL.
    monitor: [f64; bod::MONITOR_LEVELS],
    detector_start_up: Time,
    nvm: nvmctrl::Times,
    analog: analog::Values,
    tcd: tcd::Settings,
}

impl Values {
    /// Those of the chip that `config` describes, whose fuses select
    /// `selected`, as the component `component` of `sim`. Or why its
    /// description does not give them.
    fn of(
        config: &Config,
        selected: &Selected,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Values, String> {
        let Config { device, params, .. } = config;
        let time = |symbol: &str| device.parameter(symbol)?.time_in(params, sim, component);
        let volts = |symbol: &str| {
            let voltage = device.parameter(symbol)?.voltage_in(params, sim, component)?;
            Ok::<_, String>(voltage.as_volts())
        };
        let oscillator = |frequency: &str, start_up: &str, nominal_hz| {
            let hz = device.parameter(frequency)?.frequency_in(params, sim, component)?.as_hz();
            if hz == 0 {
                return Err(format!("parameter {frequency}: an oscillator does not run at 0 Hz"));
            }
            Ok(Oscillator { rate: Rate { hz, nominal_hz }, start_up: time(start_up)? })
        };
        let level = selected.detector.level;
        let brown_out = volts(&format!("VBOD({level})"))?;
        let mut monitor = [0.0; bod::MONITOR_LEVELS];
        for (setting, monitor) in monitor.iter_mut().enumerate() {
            let above = device.parameter(&format!("VVLM({setting})"))?;
            let above = above.ratio_in(params, sim, component)?.as_fraction();
            *monitor = brown_out * (1.0 + above);
        }
        let levels = reset::Levels {
            vbot: brown_out,
            hysteresis: volts(&format!("VHYS({level})"))?,
            shortest_drop: time("tBOD")?,
        };
        let is_enabled = selected.detector.active != bod::Active::Disabled;
        let osc20m = oscillator(
            &format!("fOSC20M({})", selected.mhz),
            "tSTART(OSC20M)",
            selected.mhz * 1_000_000,
        )?;
        Ok(Values {
            osc20m,
            osculp32k: oscillator("fOSCULP32K", "tSTART(OSCULP32K)", ULP_HZ)?,
            wake_up: time("tWAKEUP")?,
            shortest_reset: time("tRST")?,
            power_on: [volts("VPOR(falling)")?, volts("VPOR(rising)")?],
            detector: is_enabled.then_some(levels),
            monitor,
            detector_start_up: time("tSTART(BOD)")?,
            nvm: nvmctrl::Times {
                write: time("tPROG(WP)")?,
                erase: time("tPROG(ER)")?,
                erase_write: time("tPROG(ERWP)")?,
                eeprom_erase: time("tPROG(EEER)")?,
            },
            analog: analog::Values::of(device, params, sim, component)?,
            tcd: tcd::Settings { osc20m, fault: selected.fault_control, errata: config.errata()? },
        })
    }
}

/// What a step of the core waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Waiting {
    /// The instruction does, with the answer.
    Instruction,
    /// The finding of a read of SRAM at the address that nothing has written:
    /// the instruction carries on with what the SRAM holds.
    Unwritten(u16),
    /// NVMCTRL ending what it does to the EEPROM or the user row: the
    /// instruction carries on with what they hold at the address.
    Eeprom(u16),
    /// NVMCTRL hearing where the instruction is, which then writes the value to
    /// the address at the cycle.
    Located(u64, u16, u8),
    /// The peripherals, or CPUINT, hearing something from the core.
    Told,
    /// The instruction, whose write is lost, with the finding of that.
    Lost,
    /// For CPUINT to know that the handler of this vector is entered, which the
    /// peripherals get to know after it.
    Entered(u32),
    /// The peripherals hearing that the chip sleeps.
    FellAsleep,
}

/// Where the chip stands in a sleep mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sleep {
    /// NVMCTRL still writes the EEPROM, so that the clock runs, up to the
    /// cycle.
    Writing(Mode, u64),
    Asleep(Mode),
    /// An interrupt has woken it, and the main clock runs from the cycle. The
    /// brown-out detector does from the other.
    Starting(u64, u64),
    /// The clock runs, and the core does from the cycle.
    Resuming(u64),
}

/// Where the chip stands with the check of the flash before the program starts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Check {
    /// A reset is over, and the core has not got to it.
    Due,
    /// It has failed, which is still to be reported.
    Failed,
    /// It has failed, so that the core runs no code.
    Halted,
    /// There is none, or it was a success.
    Over,
}

/// The registers that CCP protects.
#[derive(Clone, Debug)]
struct Protected {
    addresses: Vec<u16>,
    /// CPUINT.CTRLA, of which it protects some bits alone.
    vectors: u16,
    /// NVMCTRL.CTRLA, which takes a signature of its own.
    commands: u16,
    /// CRCSCAN.CTRLA, which it does not protect.
    scans: u16,
    /// Every address is below this.
    end: u16,
}

/// The AVRxt core as the core of a [`Machine`], with what of the chip decides
/// what it does next.
#[derive(Clone, Debug)]
pub struct Processor {
    pub cpu: Cpu,
    waiting: Option<Waiting>,
    sleep: Option<Sleep>,
    /// The mode that the SLEEP in progress enters.
    entering: Option<Mode>,
    protected: Protected,
    cpuint: PeripheralId,
    slpctrl: PeripheralId,
    clkctrl: PeripheralId,
    bod: PeripheralId,
    wdt: PeripheralId,
    nvmctrl: PeripheralId,
    crcscan: PeripheralId,
    /// CRCSCAN may have been asked for a scan, or `check` is not over.
    scans: bool,
    check: Check,
    /// How many bytes of flash the check reads, if there is one.
    checks: Option<u32>,
    /// The boot section gets locked once the program leaves it.
    boot_locks: bool,
    /// CPUINT as it was when the core became idle.
    vectors: Cpuint,
    /// Where the application section starts, in words.
    application: u32,
    vector_words: u32,
    /// The interrupt request lines that wake the chip from standby and from
    /// power-down mode.
    wake_standby: u64,
    wake_power_down: u64,
}

impl Processor {
    /// The interrupt request lines that wake the chip from `mode`.
    fn wake(&self, mode: Mode) -> u64 {
        match mode {
            Mode::Idle => u64::MAX,
            Mode::Standby => self.wake_standby,
            Mode::PowerDown => self.wake_power_down,
        }
    }

    /// The interrupt of `lines` that the core takes now, as `cpuint` chooses.
    fn takes(&self, lines: u64, cpuint: &Cpuint) -> Option<Interrupt> {
        let can = |interrupt: &Interrupt| match interrupt.level {
            Level::NonMaskable => self.cpu.can_interrupt_non_maskable(),
            Level::Normal | Level::High => self.cpu.can_interrupt(),
        };
        (lines != 0).then(|| cpuint.choose(lines)).flatten().filter(can)
    }

    /// The core has nothing to do before an interrupt, but for repeating a loop
    /// of `cycles`.
    fn idle(&mut self, cycles: u64, chip: &Chip) -> CoreStep {
        self.vectors.clone_from(chip.io.peripherals.typed(self.cpuint));
        CoreStep::Idle(cycles)
    }

    /// Tell the peripherals or CPUINT `request`, at the cycle that the core has
    /// reached.
    fn tell(&mut self, request: Request) -> CoreStep {
        self.waiting = Some(Waiting::Told);
        CoreStep::Waiting(self.cpu.cycles, request)
    }

    /// Go on sleeping or waking, given the interrupt requests `lines`. None
    /// once the core runs again.
    fn sleep_on(
        &mut self,
        sleep: Sleep,
        lines: u64,
        chip: &Chip,
    ) -> Result<Option<CoreStep>, ComponentFault> {
        let now = self.cpu.cycles;
        if let Sleep::Writing(mode, _) | Sleep::Asleep(mode) = sleep {
            let waking = lines & self.wake(mode);
            let cpuint = chip.io.peripherals.typed(self.cpuint);
            if waking != 0 && self.takes(waking, cpuint).is_none() {
                return Err(ComponentFault::Unmodelled {
                    what: "a wake-up by an interrupt that the CPU cannot take, as its I is clear \
                           or its level is not above the one that is executing,",
                });
            }
        }
        match sleep {
            Sleep::Writing(mode, _) if lines & self.wake(mode) != 0 => {
                self.sleep = Some(Sleep::Resuming(now + WAKE_UP_CYCLES));
            }
            Sleep::Writing(mode, over) if now >= over => return Ok(Some(self.stop(mode))),
            Sleep::Asleep(mode) if lines & self.wake(mode) == 0 => {}
            Sleep::Asleep(mode) => {
                let peripherals = &chip.io.peripherals;
                self.sleep = Some(match mode {
                    Mode::Idle => Sleep::Resuming(now + WAKE_UP_CYCLES),
                    Mode::Standby | Mode::PowerDown => {
                        // A timer may have kept the clock running.
                        let start_up = if chip.shared::<Shared>().clock_users != 0 {
                            Time::ZERO
                        } else {
                            peripherals.typed::<Clkctrl>(self.clkctrl).regs(|r| r.start_up(mode))
                        };
                        let detector = peripherals.typed::<Bod>(self.bod).regs(bod::Regs::wait);
                        let clock = chip.clock();
                        let after = |time| clock.edge_at_or_after(clock.time_of_edge(now) + time);
                        Sleep::Starting(after(start_up), after(detector))
                    }
                });
            }
            Sleep::Starting(clock, detector) if now >= clock => {
                self.sleep = Some(Sleep::Resuming((now + WAKE_UP_CYCLES).max(detector)));
                return Ok(Some(self.tell(Request::Sleep(None))));
            }
            Sleep::Resuming(at) if now >= at => {
                self.sleep = None;
                self.cpu.sleeping = false;
                return Ok(None);
            }
            Sleep::Writing(..) | Sleep::Starting(..) | Sleep::Resuming(_) => {}
        }
        Ok(Some(self.idle(1, chip)))
    }

    /// Go on with the check of the flash before the program starts, whose time
    /// the reset has taken. None once the program may run.
    fn check_on(&mut self, mem: &Memory, chip: &Chip) -> Option<CoreStep> {
        match self.check {
            Check::Due => {
                self.check = Check::Over;
                let bytes = self.checks?;
                let words = mem.flash_start(bytes / 2).expect("a reset clears BOOTLOCK");
                let is_ok = crcscan::checksum(words) == 0;
                if !is_ok {
                    self.check = Check::Failed;
                }
                Some(self.tell(Request::Signal(self.crcscan, crcscan::checked(is_ok))))
            }
            Check::Failed => {
                self.check = Check::Halted;
                Some(self.tell(Request::Report(FindingKind::Assertion, CHECK)))
            }
            Check::Halted => Some(self.idle(1, chip)),
            Check::Over => None,
        }
    }

    /// Begin the scan of flash that CRCSCAN has been asked for, once it is
    /// time.
    fn scan(&mut self, mem: &Memory, chip: &Chip) -> Result<Option<CoreStep>, ComponentFault> {
        if self.check != Check::Over
            && let Some(step) = self.check_on(mem, chip)
        {
            return Ok(Some(step));
        }
        let begins = chip.io.peripherals.typed::<Crcscan>(self.crcscan).regs(crcscan::Regs::begins);
        let Some((at, bytes)) = begins else {
            self.scans = false;
            return Ok(None);
        };
        if self.cpu.cycles < at {
            return Ok(None);
        }
        self.scans = false;
        let words = mem.flash_start(bytes / 2).ok_or(ComponentFault::Undefined {
            what: "a scan by CRCSCAN while BOOTLOCK hides the boot section",
        })?;
        let is_ok = crcscan::checksum(words) == 0;
        Ok(Some(self.tell(Request::Signal(self.crcscan, crcscan::begun(is_ok)))))
    }

    /// Have the main clock stop in the sleep mode `mode`.
    fn stop(&mut self, mode: Mode) -> CoreStep {
        self.sleep = Some(Sleep::Asleep(mode));
        self.waiting = Some(Waiting::FellAsleep);
        CoreStep::Waiting(self.cpu.cycles, Request::Sleep(Some(mode.code())))
    }

    /// What a write of `value` to `addr` puts there, if CCP protects it. None
    /// if that leaves the register unchanged.
    fn protect(&self, addr: u16, value: u8, chip: &Chip) -> Result<Option<u8>, ComponentFault> {
        let protected = &self.protected;
        if addr >= protected.end || !protected.addresses.contains(&addr) {
            return Ok(Some(value));
        }
        // What the register is left with without the change.
        let kept = (addr == protected.vectors).then(|| {
            let old = chip.io.peripherals.typed::<Cpuint>(self.cpuint).control();
            old & cpuint::PROTECTED | value & !cpuint::PROTECTED
        });
        match self.cpu.protection() {
            Protection::IoRegisters if addr != protected.commands => Ok(Some(value)),
            Protection::SelfProgramming if addr == protected.commands => Ok(Some(value)),
            Protection::Doubtful if kept != Some(value) => Err(ComponentFault::Unmodelled {
                what: "a write of a protected register after one of SRAM, which DS40002204A \
                       section 8.5.7.1 has end the protected change and Microchip's simulator \
                       does not,",
            }),
            _ => Ok(kept),
        }
    }

    /// What `step` of the core comes to for the chip.
    fn follow(
        &mut self,
        mut step: Step,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        loop {
            let (cycle, access) = match step {
                Step::Ran(_) => return Ok(self.ran(chip)),
                Step::Waiting { cycle, access } => (cycle, access),
            };
            let at = self.cpu.cycles + u64::from(cycle);
            let answer = match access {
                Access::Read(addr) if mem.is_sram(addr) => {
                    self.waiting = Some(Waiting::Unwritten(addr));
                    let report = Request::Report(FindingKind::UnwrittenMemory, BY);
                    return Ok(CoreStep::Waiting(at, report));
                }
                Access::Read(addr) if mem.is_eeprom(addr) => {
                    self.waiting = Some(Waiting::Eeprom(addr));
                    let read = IoAccess::Read(addr.into(), Size::Byte);
                    return Ok(CoreStep::Waiting(at, Request::Access(read)));
                }
                Access::Read(addr) => {
                    self.waiting = Some(Waiting::Instruction);
                    let read = IoAccess::Read(addr.into(), Size::Byte);
                    return Ok(CoreStep::Waiting(at, Request::Access(read)));
                }
                // A write takes effect at the end of its cycle.
                Access::Write(addr, value) => match self.protect(addr, value, chip)? {
                    Some(value) if self.is_located(addr) => {
                        self.waiting = Some(Waiting::Located(at + 1, addr, value));
                        let here = nvmctrl::located(self.cpu.at());
                        return Ok(CoreStep::Waiting(at, Request::Signal(self.nvmctrl, here)));
                    }
                    Some(value) => {
                        self.scans |= addr == self.protected.scans && value & crcscan::ENABLE != 0;
                        self.waiting = Some(Waiting::Instruction);
                        let write = IoAccess::Write(addr.into(), Size::Byte, value.into());
                        return Ok(CoreStep::Waiting(at + 1, Request::Access(write)));
                    }
                    None => 0,
                },
                Access::Lost => {
                    self.waiting = Some(Waiting::Lost);
                    let report = Request::Report(FindingKind::Erratum, LOST);
                    return Ok(CoreStep::Waiting(at, report));
                }
                Access::WriteBit(addr, bit, value) => {
                    self.waiting = Some(Waiting::Instruction);
                    let write = IoAccess::WriteBit(addr.into(), bit, value);
                    return Ok(CoreStep::Waiting(at + 1, Request::Access(write)));
                }
                Access::Sleep => {
                    let mode = chip.io.peripherals.typed::<Slpctrl>(self.slpctrl).mode();
                    self.entering = mode.map_err(|fault| named("SLPCTRL", fault))?;
                    self.entering.is_some().into()
                }
                Access::WatchdogRestart => {
                    self.waiting = Some(Waiting::Instruction);
                    return Ok(CoreStep::Waiting(at, Request::Signal(self.wdt, wdt::RESTART)));
                }
            };
            step = self.cpu.resume(mem, Ok(answer))?;
        }
    }

    /// Whether NVMCTRL has to know where the code is that writes to `addr`.
    fn is_located(&self, addr: u16) -> bool {
        let commands = self.protected.commands;
        addr == commands || addr == commands + nvmctrl::CTRLB as u16
    }

    /// What an instruction that is over comes to.
    fn ran(&mut self, chip: &Chip) -> CoreStep {
        if let Some(mode) = self.entering.take() {
            if mode == Mode::Idle {
                self.sleep = Some(Sleep::Asleep(mode));
                return self.tell(Request::Signal(self.nvmctrl, nvmctrl::SLEPT));
            }
            let nvmctrl = chip.io.peripherals.typed::<Nvmctrl>(self.nvmctrl);
            let Some(over) = nvmctrl.regs(nvmctrl::Regs::busy_until) else {
                return self.stop(mode);
            };
            self.sleep = Some(Sleep::Writing(mode, chip.clock().edge_at_or_after(over)));
            return self.idle(1, chip);
        }
        if self.cpu.returned() {
            return self.tell(Request::Signal(self.cpuint, cpuint::RETI));
        }
        CoreStep::Running
    }
}

/// `fault` as that of the peripheral `peripheral`.
fn named(peripheral: &str, fault: PeripheralFault) -> ComponentFault {
    ComponentFault::Peripheral { peripheral: peripheral.to_owned(), fault }
}

/// The input that reads the pin on `net` by `thresholds`, against the rails of
/// the chip being built.
fn input(sim: &mut Builder, net: NetId, thresholds: &[(f64, Thresholds)]) -> InputId {
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let now = sim.now();
    sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now)
}

/// The pads of a chip, for its ports, and for the peripherals whose signals are
/// on them.
struct Pads<'a> {
    device: &'a Description,
    /// What the peripherals on them do otherwise than the datasheet says.
    errata: Errata,
    /// Which port each pad of the device belongs to, of PORTA to PORTC, and
    /// what is on it.
    pads: Vec<(usize, port::Pin)>,
    /// The signals that the pads can have, by name. What a signal is told apart
    /// by is where it is here.
    signals: Vec<&'a str>,
}

impl<'a> Pads<'a> {
    /// The pads of `device` on the nets `pins`, driven as `drivers` say.
    fn new(
        device: &'a Description,
        errata: Errata,
        drivers: &PadDrivers,
        pins: &BTreeMap<String, NetId>,
        sim: &mut Builder,
    ) -> Pads<'a> {
        let pads = device.pads.iter().map(|pad| {
            let net = pins[&pad.name];
            let input = input(sim, net, &device.thresholds);
            let driver = sim.driver_add(net, drivers.of(&pad.name));
            (port_number(&pad.port), port::Pin { net, input, driver })
        });
        let pads = pads.collect();
        let functions = device.pads.iter().flat_map(|pad| &pad.functions);
        let mut signals: Vec<_> = functions.map(|(name, _)| &name[..]).collect();
        signals.sort_unstable();
        signals.dedup();
        Pads { device, errata, pads, signals }
    }

    /// Where the registers of the port are that is number `number`.
    fn port_base(&self, number: usize) -> u16 {
        let mut ports = self.device.peripherals.iter().filter(|other| other.kind == "port");
        let port = ports.find(|port| port_number(&port.name) == number);
        port.expect("a pad has a port").base
    }

    /// Whether the bit of PORTMUX that moves the signal `name` moves others to
    /// pins of the chip, but there is no such pin for this one. Notes 3 and 4
    /// to table 5-1 of DS40002287A.
    fn is_astray(&self, name: &str) -> bool {
        let moved = Selection::of(name, true, self.errata, self.device.series);
        let functions = self.device.pads.iter().flat_map(|pad| &pad.functions);
        let mut alternatives = functions.filter(|(_, is_alternative)| *is_alternative);
        let has_own = alternatives.clone().any(|(signal, _)| signal == name);
        !has_own
            && alternatives.any(|(signal, _)| {
                moved.is_with(Selection::of(signal, true, self.errata, self.device.series))
            })
    }

    /// The signal `name` as an output of a peripheral.
    fn output(&self, name: &str) -> Output {
        let index = self.signals.iter().position(|&signal| signal == name);
        // One that the package has no pin for goes nowhere.
        let Some(index) = index else { return Output::default() };
        let places = self.input(name).places;
        let mut ports: Vec<_> = places.iter().map(|place| self.port_base(place.port)).collect();
        ports.dedup();
        Output { index: index as u32, ports, inside: None }
    }

    /// The signal `name` as an output of a peripheral that the CCL can have
    /// too.
    fn waveform(&self, name: &str, events: &EventNets) -> Output {
        Output { inside: events.waveform(name), ..self.output(name) }
    }

    /// The signal `name` as an input of a peripheral.
    fn input(&self, name: &str) -> Input {
        let places = self.device.pads.iter().zip(&self.pads).flat_map(|(pad, &(port, pin))| {
            let functions = pad.functions.iter().filter(|(signal, _)| signal == name);
            functions.map(move |&(_, is_alternative)| Place {
                selection: Selection::of(name, is_alternative, self.errata, self.device.series),
                port,
                bit: pad.bit,
                net: pin.net,
                input: pin.input,
            })
        });
        Input { places: places.collect() }
    }

    /// The port that `peripheral` describes, whose PA0 is `pin_0`, and where
    /// the registers of its virtual port are. The pad `reset` is the RESET pin.
    fn port(
        &self,
        peripheral: &PeripheralDescription,
        pin_0: (Role, Time),
        reset: Option<&str>,
        sim: &mut Builder,
    ) -> Result<(port::Port, u16), String> {
        let (device, name) = (self.device, &peripheral.name);
        let virtual_name = format!("V{name}");
        let virtual_port = device.peripherals.iter().find(|other| other.name == virtual_name);
        let virtual_base =
            virtual_port.ok_or_else(|| format!("{name} has no {virtual_name}"))?.base;
        let number = port_number(name);
        let mut placed = port::Placed {
            number,
            base: peripheral.base,
            virtual_base,
            irq: peripheral.interrupt("PORT")?,
            pins: [None; 8],
            readers: ["evsys", "ccl"].map(|kind| Some(device.peripheral(kind)?.base)),
            pin_0: if number == 0 { pin_0 } else { (Role::Io, Time::ZERO) },
            reset: 0,
        };
        let mut functions = Vec::new();
        for (pad, &(port, pin)) in device.pads.iter().zip(&self.pads) {
            if port != number {
                continue;
            }
            placed.pins[usize::from(pad.bit)] = Some(pin);
            if reset == Some(&pad.name) {
                placed.reset = 1 << pad.bit;
            }
            functions.extend(pad.functions.iter().map(|(signal, is_alternative)| {
                let index = self.signals.binary_search(&&signal[..]).expect("it has all");
                let series = device.series;
                let selection = Selection::of(signal, *is_alternative, self.errata, series);
                let is_event = signal.starts_with("EVSYS.");
                let is_astray = self.is_astray(signal);
                port::Function { index: index as u32, bit: pad.bit, selection, is_event, is_astray }
            }));
        }
        let (port, drives) = port::new(placed, functions);
        let now = sim.now();
        for (driver, drive) in drives {
            sim.nets_mut().drive(driver, drive, now);
        }
        Ok((port, virtual_base))
    }

    /// Add what `peripheral` describes to `peripherals`: one that has signals
    /// on pins or events, or one without a model.
    fn peripheral(
        &self,
        peripheral: &PeripheralDescription,
        values: &Values,
        events: &EventNets,
        peripherals: &mut Peripherals,
    ) -> Result<PeripheralId, String> {
        let name = &peripheral.name;
        Ok(match &peripheral.kind[..] {
            "ccl" => peripherals.push(name, self.ccl(peripheral, events)?),
            "evsys" => peripherals.push(name, self.evsys(peripheral, events)),
            "rtc" => {
                let irqs = [peripheral.interrupt("CNT")?, peripheral.interrupt("PIT")?];
                let generators = events.generators(rtc::EVENTS);
                let hz = values.osculp32k.rate.hz;
                peripherals.push(
                    name,
                    rtc::new(peripheral.base, irqs, hz, generators, self.device, self.errata),
                )
            }
            "spi" => peripherals.push(name, self.spi(peripheral, events)?),
            "tca" => peripherals.push(name, self.tca(peripheral, events)?),
            "tcb" => peripherals.push(name, self.tcb(peripheral, events)?),
            "tcd" => peripherals.push(name, self.tcd(peripheral, events, values.tcd)?),
            "twi" => peripherals.push(name, self.twi(peripheral)?),
            "usart" => {
                let clock_start_up = values.osc20m.start_up;
                peripherals.push(name, self.usart(peripheral, events, clock_start_up)?)
            }
            _ => peripherals.push(name, Unmodelled::new(peripheral)),
        })
    }

    /// The CCL that `peripheral` describes.
    fn ccl(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
    ) -> Result<ccl::Ccl, String> {
        let name = &peripheral.name;
        let event = |lut, number| {
            let user = format!("{name}_LUT{lut}EV{number}");
            Ok::<_, String>(events.user(&user).ok_or_else(|| format!("{user} is no user"))?.0)
        };
        let lut = |lut| {
            Ok::<_, String>(ccl::LutWires {
                pins: std::array::from_fn(|pin| self.input(&format!("{name}.LUT{lut}_IN{pin}"))),
                events: [event(lut, 0)?, event(lut, 1)?],
                output: self.output(&format!("{name}.LUT{lut}_OUT")),
            })
        };
        let sources = self.device.peripherals.iter();
        let sources =
            sources.filter(|other| matches!(&other.kind[..], "ac" | "tca" | "tcb" | "tcd"));
        let (luts, irq) = match self.device.series {
            Series::ZeroAndOne => (2, None),
            Series::Two => (4, Some(peripheral.interrupt("CCL")?)),
        };
        let wires = ccl::Wires {
            series: self.device.series,
            luts: (0..luts).map(lut).collect::<Result<_, _>>()?,
            irq,
            waveforms: events.waveforms(),
            sources: sources.map(|other| other.base).collect(),
            generators: events.generators(["CCL_LUT0", "CCL_LUT1", "CCL_LUT2", "CCL_LUT3"]),
        };
        Ok(ccl::new(peripheral.base, wires, self.errata))
    }

    /// The event system that `peripheral` describes.
    fn evsys(&self, peripheral: &PeripheralDescription, events: &EventNets) -> evsys::Evsys {
        let mut pins = [[None; 8]; 3];
        for (pad, &(port, pin)) in self.device.pads.iter().zip(&self.pads) {
            pins[port][usize::from(pad.bit)] = Some((pin.net, pin.input));
        }
        let series = self.device.series;
        let users = evsys::users(series).iter().map(|user| match events.user(user) {
            Some((_, driver)) => match events.user(&format!("{user}_ASYNC")) {
                Some((_, other)) => evsys::User::Both(driver, other),
                None => evsys::User::Net(driver),
            },
            None if user.starts_with("EVOUT") => {
                evsys::User::Pin(self.output(&format!("{}.{user}", peripheral.name)))
            }
            None => evsys::User::Missing,
        });
        let generators = self.device.peripherals.iter();
        let generators = generators.filter(|other| {
            match &other.kind[..] {
                "ac" | "ccl" | "rtc" | "tca" | "tcb" | "tcd" => true,
                // The ADCs of the 0- and 1-series have no events.
                "adc" => series == Series::Two,
                _ => false,
            }
        });
        let wires = evsys::Wires {
            series,
            channels: evsys::channels(&peripheral.registers),
            pins,
            events: events.events(),
            users: users.collect(),
            generators: generators.map(|other| other.base).collect(),
        };
        evsys::new(peripheral.base, wires)
    }

    /// The SPI that `peripheral` describes.
    fn spi(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
    ) -> Result<spi::Spi, String> {
        let signal = |signal: &str| format!("{}.{signal}", peripheral.name);
        let wires = spi::Wires {
            sck: self.waveform(&signal("SCK"), events),
            sck_in: self.input(&signal("SCK")),
            mosi: self.waveform(&signal("MOSI"), events),
            mosi_in: self.input(&signal("MOSI")),
            miso: self.output(&signal("MISO")),
            miso_in: self.input(&signal("MISO")),
            ss: self.output(&signal("SS")),
            ss_in: self.input(&signal("SS")),
        };
        Ok(spi::new(peripheral.base, peripheral.interrupt("INT")?, wires))
    }

    /// The timer/counter A that `peripheral` describes.
    fn tca(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
    ) -> Result<tca::Tca, String> {
        let name = &peripheral.name;
        let names =
            ["OVF_LUNF", "HUNF", "CMP0", "CMP1", "CMP2"].map(|event| format!("{name}_{event}"));
        let waveforms = [0, 1, 2].map(|output| format!("{name}.WO{output}"));
        let (event, _) = events.user(name).ok_or_else(|| format!("{name} gets no events"))?;
        let followers = self.device.peripherals.iter().filter(|other| other.kind == "tcb");
        let wires = tca::Wires {
            outputs: std::array::from_fn(|output| self.output(&format!("{name}.WO{output}"))),
            event,
            event_b: events.user(&format!("{name}_CNTB")).map(|(net, _)| net),
            generators: events.generators(names.iter().map(|name| &name[..])),
            waveforms: events.waveform_generators(waveforms.iter().map(|name| &name[..])),
            followers: followers.map(|other| other.base).collect(),
        };
        let interrupts = tca::Interrupts {
            overflow: peripheral.interrupt("OVF")?,
            high_underflow: peripheral.interrupt("HUNF")?,
            compare: [
                peripheral.interrupt("CMP0")?,
                peripheral.interrupt("CMP1")?,
                peripheral.interrupt("CMP2")?,
            ],
        };
        Ok(tca::new(peripheral.base, interrupts, wires))
    }

    /// The timer/counter B that `peripheral` describes.
    fn tcb(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
    ) -> Result<tcb::Tcb, String> {
        let name = &peripheral.name;
        let (event, _) = events.user(name).ok_or_else(|| format!("{name} gets no events"))?;
        let mut others = self.device.peripherals.iter().filter(|other| other.kind == "tcb");
        let number = others.position(|other| other.name == *name).unwrap_or(0);
        let wires = tcb::Wires {
            output: self.output(&format!("{name}.WO")),
            series: self.device.series,
            event,
            asynchronous: events.user(&format!("{name}_ASYNC")).map_or(event, |(net, _)| net),
            count: events.user(&format!("{name}_COUNT")).map(|(net, _)| net),
            generators: events.generators([&name[..], &format!("{name}_OVF")]),
            waveforms: events.waveform_generators([&format!("{name}.WO")[..]]),
            tca: self.device.peripheral("tca").map(|tca| tca.base),
        };
        let irq = peripheral.interrupt("INT")?;
        Ok(tcb::new(peripheral.base, number as u32, irq, wires, self.errata))
    }

    /// The TCD that `peripheral` describes.
    fn tcd(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
        settings: tcd::Settings,
    ) -> Result<tcd::Tcd, String> {
        let name = &peripheral.name;
        let user = |number| {
            let user = format!("{name}_EV{number}");
            Ok::<_, String>(events.user(&user).ok_or_else(|| format!("{user} is no user"))?.0)
        };
        let interrupts = tcd::Interrupts {
            overflow: peripheral.interrupt("OVF")?,
            trigger: peripheral.interrupt("TRIG")?,
        };
        let generators = ["CMPBCLR", "CMPASET", "CMPBSET", "PROGEV"];
        let generators = generators.map(|event| format!("{name}_{event}"));
        let waveforms = ["WOA", "WOB"].map(|output| format!("{name}.{output}"));
        let wires = tcd::Wires {
            outputs: ["WOA", "WOB", "WOC", "WOD"]
                .map(|output| self.output(&format!("{name}.{output}"))),
            inputs: [user(0)?, user(1)?],
            generators: events.generators(generators.iter().map(|name| &name[..])),
            waveforms: events.waveform_generators(waveforms.iter().map(|name| &name[..])),
        };
        Ok(tcd::new(peripheral.base, interrupts, wires, settings))
    }

    /// The TWI that `peripheral` describes.
    fn twi(&self, peripheral: &PeripheralDescription) -> Result<twi::Twi, String> {
        let signal = |signal: &str| format!("{}.{signal}", peripheral.name);
        let wires = twi::Wires {
            scl: self.output(&signal("SCL")),
            scl_in: self.input(&signal("SCL")),
            sda: self.output(&signal("SDA")),
            sda_in: self.input(&signal("SDA")),
        };
        let interrupts = twi::Interrupts {
            slave: peripheral.interrupt("TWIS")?,
            master: peripheral.interrupt("TWIM")?,
        };
        Ok(twi::new(peripheral.base, interrupts, wires, self.errata))
    }

    /// The USART that `peripheral` describes.
    fn usart(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
        clock_start_up: Time,
    ) -> Result<Usart, String> {
        let signal = |signal: &str| format!("{}.{signal}", peripheral.name);
        let wires = usart::Wires {
            txd: self.waveform(&signal("TXD"), events),
            txd_in: self.input(&signal("TXD")),
            rxd: self.input(&signal("RXD")),
            xck: self.waveform(&signal("XCK"), events),
            xck_in: self.input(&signal("XCK")),
            xdir: self.output(&signal("XDIR")),
            event: events.user(&peripheral.name).ok_or("the USART is no user of events")?.0,
        };
        let interrupts = usart::Interrupts {
            receive: peripheral.interrupt("RXC")?,
            empty: peripheral.interrupt("DRE")?,
            transmit: peripheral.interrupt("TXC")?,
        };
        let series = self.device.series;
        Ok(usart::new(peripheral.base, interrupts, wires, clock_start_up, series, self.errata))
    }
}

/// Which of PORTA to PORTC the port `name` is.
fn port_number(name: &str) -> usize {
    match name {
        "PORTA" => 0,
        "PORTB" => 1,
        _ => 2,
    }
}

/// The registers of the brown-out detector that `peripheral` describes, and the
/// detector itself, if `values` have one.
fn new_bod(
    peripheral: &PeripheralDescription,
    settings: bod::Settings,
    values: &Values,
    sim: &mut Builder,
) -> Result<(Bod, Option<reset::Detector>), String> {
    let irq = peripheral.interrupt("VLM")?;
    let Some(levels) = values.detector else {
        return Ok((bod::new(peripheral.base, irq, settings, None), None));
    };
    let off = sim.net_add(format!("{}.OFF", peripheral.name));
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let now = sim.now();
    let monitor =
        values.monitor.map(|volts| sim.nets_mut().crossing_add(rails.vcc, rails.gnd, volts, now));
    let wires = bod::Wires { monitor, off: sim.driver_add(off, INTERNAL) };
    let registers = bod::new(peripheral.base, irq, settings, Some(wires));
    Ok((registers, Some(reset::Detector::new(sim, levels, off))))
}

/// What resets the chip: its reset pin, if it has one, its power-on reset and
/// its brown-out detector. After each, the chip starts `start_up` later, and at
/// once at the start of the simulation if `power_on` is false.
fn new_reset(
    pin: Option<InputId>,
    start_up: Time,
    power_on: bool,
    detector: Option<reset::Detector>,
    values: &Values,
    sim: &mut Builder,
) -> Async<reset::Logic> {
    let [falling, rising] = values.power_on;
    let supply = reset::PowerOn::new(sim, falling, rising);
    let start_up = reset::StartUp::Timed(start_up);
    reset::logic(pin, values.shortest_reset, start_up, power_on, None, supply, detector)
}

/// The nets of the pads of `device`, those that `wiring` puts on the board's
/// and a new one for each other.
fn pin_nets(
    device: &Description,
    wiring: Wiring,
    sim: &mut Builder,
) -> Result<BTreeMap<String, NetId>, BuildError> {
    let mut pins = wiring.pads;
    let names = || device.pads.iter().map(|pad| &pad.name);
    if let Some(pad) = pins.keys().find(|&pin| names().all(|name| name != pin)) {
        let mut pads: Vec<String> = names().cloned().collect();
        pads.sort();
        let (chip, pad) = (device.name.clone(), pad.clone());
        return Err(BuildError::NoSuchPad(NoSuchPad { chip, pad, pads }));
    }
    for name in names() {
        pins.entry(name.clone()).or_insert_with(|| sim.net_add(name));
    }
    Ok(pins)
}

impl Core for Processor {
    type Memory = Memory;
    type Config = Config;

    fn supplies(config: &Config) -> Vec<SupplyPin> {
        config.device.supplies.clone()
    }

    /// Every mode but idle.
    fn stops_clock(mode: u32) -> bool {
        mode != Mode::Idle.code()
    }

    /// The chip adds a net to `sim` for each pin that `wiring` does not put on
    /// a net of the board, named like `PA3`.
    fn build(sim: &mut Builder, config: Config, wiring: Wiring) -> Result<Mcu, BuildError> {
        let device = config.device;
        let refuse = |why: String| BuildError::Config { chip: device.name.clone(), why };
        let pins = pin_nets(device, wiring, sim)?;
        let (peripherals, map, start) = peripherals(sim, &config, &pins).map_err(refuse)?;
        let id = |kind: &str| {
            let name = device.peripheral(kind).map(|peripheral| &peripheral.name[..]);
            let found = name.and_then(|name| peripherals.find(name));
            found.ok_or_else(|| refuse(format!("it needs a peripheral of the kind {kind}")))
        };
        let (cpuint, slpctrl) = (id("cpuint")?, id("slpctrl")?);
        let (clkctrl, bod, wdt) = (id("clkctrl")?, id("bod")?, id("wdt")?);
        let (nvmctrl, crcscan) = (id("nvmctrl")?, id("crcscan")?);
        let sram = device.memories.sram;
        let errata = config.errata().map_err(refuse)?;
        let sleep_control = device.peripheral("slpctrl").expect("it has one").base;
        let cpu = Cpu::new(cpu::Config {
            pc_mask: u32::from(device.memories.flash.size) / 2 - 1,
            ram_start: sram.start,
            ram_end: sram.start + (sram.size - 1),
            lost_writes: errata.has(Erratum::LostWrite).then_some(sleep_control),
            // A vector has room for a JMP on a chip that has it: DS40002198B
            // table 7-3, and table 7-2 of the datasheets.
            long_jumps: device.vector_words == 2,
        });
        let processor = Processor {
            cpu,
            waiting: None,
            sleep: None,
            entering: None,
            protected: protected(device),
            vectors: peripherals.typed::<Cpuint>(cpuint).clone(),
            cpuint,
            slpctrl,
            clkctrl,
            bod,
            wdt,
            nvmctrl,
            crcscan,
            scans: start.check.is_some(),
            check: Check::Due,
            checks: start.check,
            boot_locks: false,
            application: start.application,
            vector_words: device.vector_words,
            wake_standby: device.wake_lines("standby"),
            wake_power_down: device.wake_lines("power_down"),
        };
        let tcd = device.peripheral("tcd").and_then(|tcd| peripherals.find(&tcd.name));
        let mut chip = Chip::new(Io::new(peripherals, map), start.rate)
            .with_shared(SharedState::new(Shared::default()));
        if let Some(tcd) = tcd {
            // Its clock need not be CLK_PER.
            let clock = chip.oscillator_add_following();
            chip.place(tcd, clock);
        }
        let memory = Memory::new(device, &config.fuses);
        Ok(Machine::new(device.name.clone(), processor, memory, chip, pins))
    }

    fn now(&self) -> u64 {
        self.cpu.cycles
    }

    fn reset(&mut self, mem: &mut Memory) {
        mem.reset();
        (self.check, self.scans) = (Check::Due, self.checks.is_some());
        self.boot_locks = false;
        (self.waiting, self.sleep, self.entering) = (None, None, None);
        self.cpu.reset();
    }

    fn power_on(&mut self, mem: &mut Memory) {
        self.reset(mem);
        self.cpu.power_on();
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        // The vectors are below 64.
        let lines = lines.low();
        if let Some(sleep) = self.sleep
            && let Some(step) = self.sleep_on(sleep, lines, chip)?
        {
            return Ok(step);
        }
        if self.scans
            && let Some(step) = self.scan(mem, chip)?
        {
            return Ok(step);
        }
        if lines != 0 {
            let cpuint = chip.io.peripherals.typed::<Cpuint>(self.cpuint);
            if let Some(interrupt) = self.takes(lines, cpuint) {
                let words = self.vector_words;
                let vector = cpuint.vector_address(interrupt, self.application, words);
                self.cpu.interrupt(mem, vector)?;
                self.waiting = Some(Waiting::Entered(interrupt.vector));
                let request = Request::Signal(self.cpuint, interrupt.entered());
                return Ok(CoreStep::Waiting(self.cpu.cycles, request));
            }
        }
        let (pc, sp) = (self.cpu.pc, self.cpu.sp);
        if self.boot_locks && pc >= self.application {
            self.boot_locks = false;
            mem.boot_lock(self.application);
        }
        let step = self.cpu.step(mem)?;
        // An instruction that jumps to itself and touches nothing changes
        // nothing, so its repetitions can be skipped until an interrupt.
        if let Step::Ran(cycles) = step
            && (self.cpu.pc, self.cpu.sp) == (pc, sp)
            && self.cpu.is_settled()
            && !self.scans
        {
            return Ok(self.idle(cycles.into(), chip));
        }
        self.follow(step, mem, chip)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        let answer = match self.waiting.take().expect("the core waits for the chip") {
            Waiting::Told => return answer.map(|_| CoreStep::Running),
            Waiting::Entered(vector) => {
                answer?;
                return Ok(self.tell(Request::Acknowledge(vector)));
            }
            Waiting::FellAsleep => return answer.map(|_| self.idle(1, chip)),
            Waiting::Instruction => answer.map(|value| value as u8),
            Waiting::Located(at, addr, value) => {
                answer?;
                let is_lock = addr != self.protected.commands && value & nvmctrl::BOOTLOCK != 0;
                self.boot_locks |= is_lock && self.cpu.at() < self.application;
                self.waiting = Some(Waiting::Instruction);
                let write = IoAccess::Write(addr.into(), Size::Byte, value.into());
                return Ok(CoreStep::Waiting(at, Request::Access(write)));
            }
            Waiting::Eeprom(addr) => {
                answer.map(|_| mem.peek(addr).expect("it is the EEPROM or the user row"))
            }
            Waiting::Lost => Ok(0),
            Waiting::Unwritten(addr) => Ok(mem.peek(addr).expect("it is SRAM")),
        };
        let step = self.cpu.resume(mem, answer)?;
        self.follow(step, mem, chip)
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        let lines = lines.low();
        match self.sleep {
            Some(Sleep::Writing(mode, over)) => {
                lines & self.wake(mode) != 0 || self.cpu.cycles >= over
            }
            Some(Sleep::Asleep(mode)) => lines & self.wake(mode) != 0,
            Some(Sleep::Starting(at, _) | Sleep::Resuming(at)) => self.cpu.cycles >= at,
            None => self.takes(lines, &self.vectors).is_some(),
        }
    }

    /// The end of a part of a wake-up.
    fn next_event(&self) -> Option<u64> {
        match self.sleep {
            Some(Sleep::Writing(_, at) | Sleep::Starting(at, _) | Sleep::Resuming(at)) => Some(at),
            Some(Sleep::Asleep(_)) | None => None,
        }
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cpu.cycles = self.cpu.cycles.max(cycle);
    }
}

/// How the chip starts.
struct Start {
    /// CLK_PER after a reset.
    rate: Rate,
    /// Where the application section starts, in words.
    application: u32,
    /// How many bytes of flash are checked before the program starts, if any.
    check: Option<u32>,
}

/// The peripherals of the chip that `config` describes, with its pins on the
/// nets `pins`, where they are on the bus, and how the chip starts. Or why it
/// would not run.
fn peripherals(
    sim: &mut Builder,
    config: &Config,
    pins: &BTreeMap<String, NetId>,
) -> Result<(Peripherals, AddressMap, Start), String> {
    let Config { device, fuses, params, skip_start_up, revision, serial, .. } = config;
    let component = sim.component();
    let selected = Selected::of(device, fuses)?;
    let values = Values::of(config, &selected, sim, component)?;
    let pads: Vec<_> = device.pads.iter().map(|pad| pad.name.clone()).collect();
    let (outputs, parameters) = (&device.outputs, &device.parameters);
    let drivers =
        PadDrivers::new(["RP", "RPD"], &pads, outputs, parameters, params, sim, component)?;
    let bonded = Pads::new(device, config.errata()?, &drivers, pins, sim);
    let events = EventNets::new(device, sim);
    let analog = Analog::new(config, &bonded, &drivers, &values.analog, sim);
    let time_out = Time::from_ps(TIME_OUT_CYCLES * 1_000_000_000_000 / values.osculp32k.rate.hz);

    let (mut peripherals, mut map) = (Peripherals::new(), AddressMap::new());
    let mut detector = None;
    for peripheral in &device.peripherals {
        let PeripheralDescription { name, base, .. } = peripheral;
        let id = match &peripheral.kind[..] {
            // The core has the CPU's registers, and a port those of its
            // virtual port.
            "cpu" | "vport" => continue,
            "bod" => {
                let start_up = values.detector_start_up;
                let settings = bod::Settings { start_up, ..selected.detector };
                let (registers, brown_out) = new_bod(peripheral, settings, &values, sim)?;
                detector = brown_out;
                peripherals.push(name, registers)
            }
            "clkctrl" => peripherals.push(
                name,
                clkctrl::new(*base, values.osc20m, values.osculp32k, device.has_crystal()),
            ),
            "cpuint" => peripherals.push(name, Cpuint::new(*base)),
            "crcscan" => {
                peripherals.push(name, crcscan::new(*base, device, &selected, bonded.errata))
            }
            "gpio" => peripherals.push(name, Storage::gpior(*base)),
            "nvmctrl" => {
                let irq = peripheral.interrupt("EE")?;
                let block = selected.blocks_writes.then_some(time_out);
                let registers =
                    nvmctrl::new(*base, irq, device, &selected, values.nvm, block, bonded.errata);
                let id = peripherals.push(name, registers);
                claim_memories(&mut map, &device.memories, id);
                id
            }
            "port" => {
                let pin_0 = (selected.pin_0, time_out);
                let (port, virtual_base) = bonded.port(peripheral, pin_0, selected.reset, sim)?;
                let id = peripherals.push(name, port);
                map.claim(virtual_base.into(), u32::from(virtual_base) + 3, id);
                id
            }
            "portmux" => peripherals.push(name, Storage::portmux(*base, device, bonded.errata)),
            "rstctrl" => peripherals.push(name, rstctrl::new(*base)),
            "sigrow" => {
                let row = Identity::sigrow(peripheral, device.signature, *serial);
                peripherals.push(name, row)
            }
            "slpctrl" => peripherals.push(name, Slpctrl::new()),
            "syscfg" => peripherals.push(name, Identity::syscfg(peripheral, *revision)),
            "wdt" => {
                let hz = values.osculp32k.rate.hz;
                peripherals.push(name, wdt::new(*base, hz, selected.watchdog))
            }
            _ => match analog.peripheral(peripheral, &events, &mut peripherals, sim)? {
                Some(id) => id,
                None => bonded.peripheral(peripheral, &values, &events, &mut peripherals)?,
            },
        };
        for (first, last) in peripheral.addresses() {
            map.claim(first, last, id);
        }
    }

    let pin = selected.reset.and_then(|pad| pins.get(pad));
    let pin = pin.map(|&net| input(sim, net, &device.reset_thresholds));
    let rate = clkctrl::reset_rate(values.osc20m.rate);
    let check = check_time(device, config.errata()?, selected.check, rate)?;
    let start_up = values.wake_up + selected.start_up + check;
    let logic = new_reset(pin, start_up, !skip_start_up, detector, &values, sim);
    peripherals.push("RESET", logic);
    let check = selected.check.map(|check| check.bytes);
    Ok((peripherals, map, Start { rate, application: selected.application, check }))
}

/// For how much longer `check` has a `device` of `errata`, whose clock has
/// `rate` then, stay in reset. Or why it cannot make it.
fn check_time(
    device: &Description,
    errata: Errata,
    check: Option<crcscan::AtStart>,
    rate: Rate,
) -> Result<Time, String> {
    let Some(check) = check else { return Ok(Time::ZERO) };
    if check.bytes != device.memories.flash.size.into() && errata.has(Erratum::CrcscanPart) {
        return Err(
            "a check of a part of the flash does not work by an erratum (CRCSRC)".to_owned()
        );
    }
    Ok(Time::from_ps(check.cycles() * 1_000_000_000_000 / rate.hz))
}

/// Have the stores to the non-volatile memories go to the peripheral `id`,
/// which has their page buffer.
fn claim_memories(map: &mut AddressMap, memories: &Memories, id: PeripheralId) {
    for memory in [memories.flash, memories.eeprom, memories.user_row] {
        let start = u32::from(memory.start);
        map.claim(start, start + u32::from(memory.size) - 1, id);
    }
}

/// The registers of `device` that CCP protects for a change with the signature
/// IOREG, of those with a model, and NVMCTRL.CTRLA, which it protects for one
/// with the signature SPM. DS40002204A tables 9-3, 10-2, 12-2, 13-3, 17-2
/// and 19-1.
fn protected(device: &Description) -> Protected {
    let base = |kind: &str| device.peripheral(kind).map(|peripheral| peripheral.base);
    let clkctrl = base("clkctrl").into_iter();
    let addresses: Vec<u16> = clkctrl
        .flat_map(|base| clkctrl::PROTECTED.map(|offset| base + offset as u16))
        .chain(base("rstctrl").map(|base| base + rstctrl::SWRR))
        .chain(base("bod").map(|base| base + bod::CTRLA as u16))
        .chain(base("wdt").into_iter().flat_map(|base| wdt::PROTECTED.map(|at| base + at as u16)))
        .chain(base("cpuint"))
        .chain(base("tcd").map(|base| base + tcd::FAULTCTRL as u16))
        .chain(base("nvmctrl"))
        .collect();
    let end = addresses.iter().max().map_or(0, |last| last + 1);
    Protected {
        addresses,
        vectors: base("cpuint").unwrap_or(0),
        commands: base("nvmctrl").unwrap_or(0),
        scans: base("crcscan").unwrap_or(0) + crcscan::CTRLA as u16,
        end,
    }
}

mod analog;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
