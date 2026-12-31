//! An MSP430FR2xx chip: the CPUX core, its memories and its peripherals,
//! built from its description.
//!
//! The memories are where the description puts them: RAM, the FRAM's main
//! memory, which holds the vectors, and its information memory. Firmware is
//! loaded into the FRAM. A read of FRAM that firmware does not fill faults:
//! it holds what the chip was shipped with. Firmware writes FRAM where
//! SYSCFG0's PFWP and DFWP let it, SLAU445I section 1.9.3: PFWP protects the
//! main memory, and DFWP the information memory. A write that they protect
//! "causes an invalid write operation", which is undefined.
//!
//! The FRAM controller has a cache, SLAU445I section 6.9. Which of the core's
//! accesses hit it depends on where its lines are, which the documents do not
//! give in full. So the model has no cache: each access to FRAM, a fetch of an
//! instruction's word, a read or a write, costs NWAITS cycles, "required for an
//! FRAM access (cache miss)", table 6-2. That is the slowest the core can run,
//! and firmware on hardware runs faster wherever it hits the cache. The core
//! waits them out once the instruction is over, so a peripheral hears of an
//! access in it as without them. An access to FRAM with MCLK above 8 MHz and
//! NWAITS = 0 is undefined, as SLASE59F section 5.3 allows it up to 8 MHz only,
//! and "a PUC might be generated", SLAU445I section 6.5. RAM holds nothing
//! known after power-on, and a read of it before a write is a finding, as on
//! the MSP430G2xx (see [`crate::chip`]). It loses what it holds in LPM3.5 and
//! LPM4.5 too.
//!
//! An instruction fetched from the peripherals' addresses, 0h to 0FFFh, causes
//! a PUC. The boot loader's memory, 1000h to 17FFh and 0FFC00h to 0FFFFFh,
//! SLASE59F table 6-23, has no model, and an access to it faults. The device
//! descriptors (TLV) at 1A00h, table 6-22, are read as a peripheral is, and a
//! fetch from them faults. What is neither is vacant memory, which reads 3FFFh,
//! and a fetch from which is taken as JMP $.
//!
//! "A device that is unprogrammed or blank is defined as having its reset
//! vector value, at memory address FFFEh, equal to FFFFh. Upon system reset
//! of a blank device, the device automatically enters operating mode LPM4",
//! SLAU445I section 1.2.1. SLAZ664S BSL18 says that an empty reset vector
//! invokes the boot loader instead, except on the revisions that the erratum
//! affects. So a blank chip of those enters LPM4, and one of any other
//! revision faults, as the boot loader has no model.
//!
//! Four advisories of SLAZ664S are findings of the chip, as what they lead
//! to may or may not happen: CS13 and PMM32, an entry to LPM3 or LPM4 with
//! an interrupt requested, while the DCO is above 2 MHz or SMCLK differs
//! from MCLK and does not run, GC4, UBDRSTEN while the core runs from FRAM
//! with MCLK above 12 MHz, and GC5, a wake-up from LPM1 to LPM4 with
//! UBDRSTEN, UBDIE or CBDIE set.
//!
//! SFR, SYS, PMM, the clock system, the watchdog, the FRAM controller, the
//! CRC module, the multiplier, the backup memory, the ports, the timers, the
//! RTC, eUSCI_A, eUSCI_B and the ADC have models. A peripheral of a
//! description without a model faults when firmware touches it, naming the
//! register.
//!
//! The chip has a pin for each pad of a port that the package of its part
//! bonds, and for RST/NMI, on the board's net or one of its own.
//!
//! The clock system gives MCLK, the chip's clock, and the watchdog runs after a
//! PUC.
//!
//! The NMIs are SYS's vectors, the system NMI's and the user NMI's, which GIE
//! does not mask. "When an NMI interrupt is accepted, other NMIs of that
//! level are automatically disabled", SLAU445I section 1.3.1, until its
//! handler returns: the core masks the NMIs of its level and below while it
//! is in progress. "Consecutive SNMIs that occur at a higher rate than they
//! can be handled (interrupt storm) allow the main program to execute one
//! instruction after the SNMI handler is finished with a RETI instruction,
//! before the SNMI handler is executed again. Consecutive SNMIs are not
//! interrupted by UNMIs in this case", section 1.3.2: a system NMI requested
//! as its handler returns masks every interrupt for the next instruction,
//! which the model takes literally, maskable ones too. A core that returns to
//! a low-power mode runs no instruction, and takes the system NMI at once.
//! Not modelled, and a fault: a maskable interrupt taken within an NMI's
//! handler, as SLAU445I does not say whether its RETI ends the masking, and
//! a user NMI requested again as its handler returns, which nothing
//! describes.

use std::collections::{BTreeMap, VecDeque};
use std::ops::Range;

use microsim_core::chip::{
    BuildError, Chip, Core, Io, IoAccess, Machine, Memory as CoreMemory, Request, SharedState,
    Step as CoreStep, SupplyPin, Wiring,
};
use microsim_core::param::{Param, Parameter, Params};
use microsim_core::part::{Item, SetupError};
use microsim_core::peripheral::task::Async;
use microsim_core::peripheral::{AddressMap, MemoryRequest, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{DriverId, NetId, Rails};
use microsim_core::sim::{Builder, Measured, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, FindingKind, Lines};
use microsim_desc::{
    Chip as Description, Function, PadDrivers, Peripheral as PeripheralDescription, Revision,
    param_set,
};
use microsim_loader::{LoadError, Segment};

use super::adc;
use super::bakmem::Bakmem;
use super::crc::Crc;
use super::cs::{Cs, Curves, Taps};
use super::frctl::{Frctl, gcctl0};
use super::mpy32::Mpy32;
use super::pmm::Pmm;
use super::reset::Rst;
use super::sfr::{RPCR, Sfr};
use super::sys::{Shared, Sys, syscfg0};
use super::tlv::{Descriptors, Tlv};
use super::vacant::{self, Vacant};
use crate::cpux::{Cpux, Step};
use crate::pin_clock::Limit;
use crate::pins::{INTERNAL, is_rst, nets, package, pad_drivers, pads, pin_nets};
use crate::port::{self, Functions, Pins};
use crate::unmodelled::Unmodelled;
use crate::{Access, Answer, Bus, Requests, Width, flag, fr2xx, i2c, spi, timer_a};

/// An MSP430FR2xx chip in a simulation.
pub type Mcu = Machine<Processor>;

/// An MSP430FR2xx chip in a simulation of its own.
pub type Standalone = microsim_core::chip::Standalone<Processor>;

/// What findings of the core name as having noticed them.
const BY: &str = "the MSP430 core";

/// The bits of SR that select a low-power mode. SLAU445I section 1.4.
const LOW_POWER: u16 = flag::CPUOFF | flag::OSCOFF | flag::SCG0 | flag::SCG1;

/// What the core asks for when a fetch causes a PUC.
const PUC: &str = "a PUC by an instruction fetch from the peripherals' addresses";

/// The address of the reset vector.
const RESET_VECTOR: u32 = crate::cpux::RESET_VECTOR;

/// The memories without a model, which an access faults on: the boot
/// loader's, SLASE59F table 6-23.
const LEFT_OUT: [(Range<u32>, ComponentFault); 2] =
    [(0x1000..0x1800, BOOT_LOADER_ACCESS), (0xF_FC00..0x10_0000, BOOT_LOADER_ACCESS)];

/// The end of the peripherals' addresses. SLAU445I section 1.9.1.
const PERIPHERALS_END: u32 = 0x1000;

/// What an access to the boot loader's memory faults with.
const BOOT_LOADER_ACCESS: ComponentFault =
    ComponentFault::Unmodelled { what: "the boot loader's memory, which is left out" };

/// What a fetch from the device descriptors faults with.
const DESCRIPTOR_FETCH: ComponentFault = ComponentFault::Unmodelled {
    what: "a fetch from the device descriptors (TLV), which hold data",
};

/// What a read of FRAM faults with before firmware is loaded there.
const UNKNOWN_FRAM: ComponentFault = ComponentFault::Undefined {
    what: "a read of FRAM that firmware does not fill, which holds what the chip was shipped \
           with",
};

/// What a write to FRAM that SYSCFG0 protects faults with.
const PROTECTED_WRITE: ComponentFault = ComponentFault::Undefined {
    what: "a write to FRAM that SYSCFG0 protects, which SLAU445I section 1.9.3 calls an invalid \
           write operation",
};

/// The fastest MCLK at which the core reaches FRAM without wait states:
/// fSYSTEM with NWAITS = 0, SLASE59F section 5.3.
const NO_WAIT_HZ: u64 = 8_000_000;

/// What an access to FRAM faults with when MCLK is faster than
/// [`NO_WAIT_HZ`] without wait states.
const TOO_FAST: ComponentFault = ComponentFault::Undefined {
    what: "an access to FRAM with MCLK above 8 MHz and NWAITS = 0, which SLASE59F section 5.3 does \
           not allow and which SLAU445I section 6.5 says might cause a PUC",
};

/// What a fetch from RAM that nothing has written faults with.
const UNWRITTEN_FETCH: ComponentFault =
    ComponentFault::Undefined { what: "an instruction fetched from RAM that nothing has written" };

/// What a read of RAM that nothing has written faults with, where it is
/// not the core's.
const UNWRITTEN_READ: ComponentFault =
    ComponentFault::Undefined { what: "a read of RAM that nothing has written" };

/// What a blank chip of a revision that SLAZ664S BSL18 does not affect
/// faults with: its empty reset vector invokes the boot loader.
const BLANK_BOOTS: ComponentFault = ComponentFault::Unmodelled {
    what: "the boot loader, which an empty reset vector invokes on revisions that SLAZ664S BSL18 \
           does not affect",
};

/// What an MSP430FR2xx chip is built from: the chip, as its description
/// gives it, its silicon revision, its part and its parameters.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Description,
    /// The silicon revision, if the description lists any.
    revision: Option<Revision>,
    /// The part, which decides the package.
    part: Option<String>,
    params: Params,
    skip_start_up: bool,
    /// The device descriptors' values that differ from unit to unit.
    descriptors: Descriptors,
    /// The temperature that the ADC's temperature sensor reads, in °C.
    temperature: Option<Measured<f64>>,
    /// The DCO's frequencies that the test gives, by DCORSEL and DCOFTRIM.
    dco: Vec<(usize, usize, Taps)>,
}

impl Config {
    /// The chip `device`, with its parameters, such as tWAKE-UP-RESET, as
    /// the simulation chooses them. Building it fails until it is given its
    /// part.
    pub fn new(device: &'static Description) -> Config {
        let revision = device.revisions.last().cloned();
        Config {
            device,
            revision,
            part: None,
            params: Params::default(),
            skip_start_up: false,
            descriptors: Descriptors::default(),
            temperature: None,
            dco: Vec::new(),
        }
    }

    /// Build the chip as its silicon revision `name`, as the chip is marked,
    /// such as `"A"`: the errata that not every revision has are those of
    /// that one. Refused if the description does not list it.
    ///
    /// Without it, the chip is of the latest revision that the description
    /// lists, the one with the highest number.
    pub fn revision(mut self, name: &str) -> Result<Config, SetupError> {
        let Description { name: chip, revisions, .. } = self.device;
        if revisions.is_empty() {
            let why = format!("the description of the {chip} lists no silicon revisions");
            return Err(SetupError::unsupported(Item::Revision, why));
        }
        let Some(revision) = revisions.iter().find(|revision| revision.name == name) else {
            let known = revisions.iter().map(|revision| &revision.name[..]);
            return Err(SetupError::unknown(chip, Item::Revision, name, known));
        };
        self.revision = Some(revision.clone());
        Ok(self)
    }

    /// Whether the chip is of one of the silicon revisions `names`.
    fn is_revision(&self, names: &[&str]) -> bool {
        self.revision.as_ref().is_some_and(|revision| names.contains(&&revision.name[..]))
    }

    /// The part, such as `MSP430FR2433IRGE`. Building the chip fails if the
    /// description has no such part.
    pub fn part(mut self, part: &str) -> Config {
        self.part = Some(part.to_owned());
        self
    }

    /// The values of the device descriptors that differ from unit to unit,
    /// SLASE59F table 6-22. Without them, those values hold nothing known, and
    /// a read of one faults.
    pub fn descriptors(mut self, descriptors: Descriptors) -> Config {
        self.descriptors = descriptors;
        self
    }

    /// The temperature that the ADC's temperature sensor reads, in °C, its
    /// errors included. It is one value for the whole run, or one that changes
    /// over time, as a [`Measured`] gives it.
    pub fn temperature(mut self, celsius: impl Into<Measured<f64>>) -> Config {
        self.temperature = Some(celsius.into());
        self
    }

    /// The DCO's frequencies at its lowest and highest taps, DCO = 0 and DCO =
    /// 511, with DCORSEL `dcorsel` and the software trim at DCOFTRIM
    /// `dcoftrim`, as measured on a unit. SLASE59F table 5-6 gives them only at
    /// DCOFTRIM 0 and 7, as parameters of the description, and the software
    /// trim faults at another DCOFTRIM without them.
    pub fn dco_trim(
        mut self,
        (dcorsel, dcoftrim): (u8, u8),
        lowest: Frequency,
        highest: Frequency,
    ) -> Result<Config, SetupError> {
        if dcorsel > 5 || dcoftrim > 7 {
            let why = format!("no DCORSEL {dcorsel} with DCOFTRIM {dcoftrim}");
            return Err(SetupError::unsupported(Item::Parameter, why));
        }
        if lowest.as_hz() == 0 || lowest >= highest {
            let why = "the DCO's lowest tap is above 0 Hz and below its highest";
            return Err(SetupError::unsupported(Item::Parameter, why));
        }
        let taps = Taps { lowest: lowest.as_hz(), highest: highest.as_hz() };
        self.dco.push((usize::from(dcorsel), usize::from(dcoftrim), taps));
        Ok(self)
    }

    /// Run the first instruction at power-on, without the wait of
    /// tWAKE-UP-RESET, as hardware never does: for tests that count cycles from
    /// power-on, and for comparisons with simulators that start at once.
    pub fn skip_start_up(mut self) -> Config {
        self.skip_start_up = true;
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as
    /// `"tWAKE-UP-RESET"`, to one of the datasheet's values or to a value of
    /// its own within the datasheet's limits. See [`microsim_core::param`].
    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.param_set(symbol, &value, false)
    }

    /// Set the parameter `symbol` as [`Config::param`] does, but to a value
    /// outside the datasheet's limits too, as of a chip out of its
    /// specification.
    pub fn param_force(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.param_set(symbol, &value, true)
    }

    /// Choose which of its datasheet's values each parameter takes that is
    /// not set by itself, in place of the simulation's choice.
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
        let (name, parameters) = (&device.name, &device.parameters);
        param_set(name, parameters, &pads(device), &mut self.params, symbol, value, force)?;
        Ok(self)
    }
}

impl From<&'static Description> for Config {
    fn from(device: &'static Description) -> Config {
        Config::new(device)
    }
}

/// The CPUX core as the core of a [`Machine`].
#[derive(Clone, Debug)]
pub struct Processor {
    pub cpu: Cpux,
    /// What the step in progress waits for the chip to do.
    waiting: Option<Waiting>,
    /// What the peripherals are still to hear of after the step, in order.
    tell: VecDeque<Request>,
    /// What the step comes to once they have.
    then: CoreStep,
    /// SR's low-power bits as the peripherals last heard of them.
    low_power: u16,
    /// The vectors that GIE does not mask, one bit each.
    nonmaskable: u64,
    /// The vectors of the interrupts whose handlers are in progress, the
    /// innermost last.
    handling: Vec<u32>,
    /// The NMI whose handler the last step returned from.
    returned: Option<u32>,
    /// The vector of the system NMI.
    system_nmi: Option<u32>,
    /// The next instruction runs with every interrupt masked: the system
    /// NMI was requested as its handler returned.
    one_instruction: bool,
    /// A blank chip enters LPM4, rather than invoking the boot loader.
    blank_sleeps: bool,
    /// An interrupt was requested as the step started.
    requested: bool,
    /// The last instruction that the core started met GC4's conditions.
    gc4: bool,
}

/// What a step of the core waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Waiting {
    /// The core does, with the answer.
    Cpu,
    /// The finding of a read of RAM at the address that nothing has
    /// written: the core carries on with what the RAM holds.
    Unwritten(u32, Width),
    /// The peripherals hearing of what the step did.
    Told,
}

impl Processor {
    fn new(nonmaskable: u64, system_nmi: Option<u32>, blank_sleeps: bool) -> Processor {
        Processor {
            cpu: Cpux::new(),
            waiting: None,
            tell: VecDeque::new(),
            then: CoreStep::Running,
            low_power: 0,
            nonmaskable,
            handling: Vec::new(),
            returned: None,
            system_nmi,
            one_instruction: false,
            blank_sleeps,
            requested: false,
            gc4: false,
        }
    }

    /// The interrupt requests of the chip's lines, one bit a vector. An NMI
    /// whose handler is in progress masks those of its level and below:
    /// "When an NMI interrupt is accepted, other NMIs of that level are
    /// automatically disabled", SLAU445I section 1.3.1, and the system NMI
    /// is above the user NMI in priority, table 1-1.
    fn requests(&self, lines: u64) -> Requests {
        if self.one_instruction {
            return Requests { maskable: 0, nonmaskable: 0 };
        }
        let nmi = self.handling.iter().filter(|&&vector| self.is_nmi(vector)).max();
        let masked = nmi.map_or(0, |&vector| u64::MAX >> (63 - vector));
        let nonmaskable = lines & self.nonmaskable & !masked;
        Requests { maskable: lines & !self.nonmaskable, nonmaskable }
    }

    fn is_nmi(&self, vector: u32) -> bool {
        self.nonmaskable & 1 << vector != 0
    }

    /// Let one instruction run if the system NMI, whose handler the last
    /// step returned from, is requested again at once, SLAU445I section
    /// 1.3.2. Fault if the user NMI is, as nothing says when its handler
    /// runs again.
    fn check_returned(&mut self, lines: u64) -> Result<(), ComponentFault> {
        match self.returned.take() {
            Some(vector) if lines & 1 << vector == 0 => Ok(()),
            Some(vector) if Some(vector) == self.system_nmi => {
                self.one_instruction = true;
                Ok(())
            }
            Some(_) => Err(ComponentFault::Unmodelled {
                what: "a user NMI requested again as its handler returns",
            }),
            None => Ok(()),
        }
    }

    /// Follow the handlers in progress as the core enters and leaves them.
    /// A maskable interrupt's handler within an NMI's faults, as SLAU445I
    /// does not say whether its RETI ends the NMI's masking.
    fn handlers_follow(&mut self, step: Step) -> Result<(), ComponentFault> {
        if let Step::Entered { vector, .. } = step {
            if !self.is_nmi(vector) && self.handling.iter().any(|&v| self.is_nmi(v)) {
                return Err(ComponentFault::Unmodelled {
                    what: "a maskable interrupt taken within an NMI's handler",
                });
            }
            self.handling.push(vector);
        }
        if matches!(step, Step::Ran(_)) && self.cpu.returned() {
            self.returned = self.handling.pop().filter(|&vector| self.is_nmi(vector));
        }
        Ok(())
    }

    /// The wait states of a step that made `fram` accesses to FRAM, which
    /// the core waits for once the step is over: NWAITS each, as if each
    /// missed the cache. Fault if MCLK is too fast for FRAM without them.
    /// See [`crate::fr2xx::frctl`].
    fn wait_states(&mut self, step: Step, fram: u32, chip: &Chip) -> Result<u64, ComponentFault> {
        if fram == 0 || matches!(step, Step::Waiting { .. }) {
            return Ok(0);
        }
        let nwaits = chip.shared::<Shared>().nwaits;
        if nwaits == 0 && chip.clock().hz() > NO_WAIT_HZ {
            return Err(TOO_FAST);
        }
        let waits = u64::from(fram) * u64::from(nwaits);
        self.cpu.skip_until(self.cpu.now() + waits);
        Ok(waits)
    }

    /// A fetch from vacant memory, and a stray read outside the memories, at
    /// the addresses `reads` are accesses too, which the peripherals hear of
    /// after the step, as reads.
    fn told_reads(&mut self, reads: [Option<u32>; 2]) {
        for addr in reads.into_iter().flatten() {
            self.tell.push_back(Request::Access(IoAccess::Read(addr, Size::Half)));
        }
    }

    /// What a step of the core comes to for the chip. `before` is the
    /// registers before a step that did not wait: one that changed none of
    /// them jumped to itself and touched only memory, so its repetitions
    /// can be skipped, in whole repetitions of its cycles and `waits`, its
    /// wait states, until an interrupt.
    fn stepped(
        &mut self,
        step: Step,
        before: Option<crate::cpux::Registers>,
        (waits, errata): (u64, Errata),
        mem: &Memory,
    ) -> Result<CoreStep, ComponentFault> {
        let now = self.cpu.now();
        self.handlers_follow(step)?;
        if let Some(before) = before {
            let gc4 = errata.gc4 && mem.is_fram(before.pc());
            if gc4 && !self.gc4 {
                self.tell.push_back(Request::Report(FindingKind::Erratum, "SLAZ664S GC4"));
            }
            self.gc4 = gc4;
        }
        let then = match step {
            Step::Waiting { cycle, access } => return Ok(self.wait(cycle, access, mem)),
            Step::Illegal { pc, opcode } => {
                return Err(ComponentFault::InvalidOpcode { pc, opcode });
            }
            Step::FetchReset { .. } => return Ok(CoreStep::Waiting(now, Request::Reset(PUC))),
            Step::Started(_) => {
                let blank = mem.value(RESET_VECTOR..RESET_VECTOR + 2) == Some(0xFFFF);
                if blank && !self.blank_sleeps {
                    return Err(BLANK_BOOTS);
                }
                if blank {
                    let mut registers = self.cpu.registers();
                    registers.r[2] |= u32::from(LOW_POWER);
                    self.cpu.registers_set(registers);
                }
                CoreStep::Running
            }
            Step::Asleep => CoreStep::Idle(1),
            Step::Ran(cycles) if before == Some(self.cpu.registers()) => {
                CoreStep::Idle(u64::from(cycles) + waits)
            }
            Step::Ran(_) | Step::Entered { .. } => CoreStep::Running,
        };
        let low_power = self.cpu.registers().sr() & LOW_POWER;
        if low_power != self.low_power {
            // The core leaves a mode with CPUOFF only as it wakes.
            let woken = self.low_power & flag::CPUOFF != 0 && self.low_power & LPM1_TO_LPM4 != 0;
            if woken && errata.gc5 {
                self.tell.push_back(Request::Report(FindingKind::Erratum, "SLAZ664S GC5"));
            }
            self.low_power = low_power;
            if low_power & LPM3 == LPM3 && self.requested {
                for by in errata.sleep.into_iter().flatten() {
                    self.tell.push_back(Request::Report(FindingKind::Erratum, by));
                }
            }
            let mode = u32::from(low_power >> 4);
            self.tell.push_back(Request::Sleep((mode != 0).then_some(mode)));
        }
        if let Step::Entered { vector, .. } = step {
            self.tell.push_back(Request::Acknowledge(vector));
        }
        self.then = then;
        Ok(self.next())
    }

    /// What the step waits for: the access, or the finding of a read of
    /// RAM that nothing has written.
    fn wait(&mut self, cycle: u64, access: Access, mem: &Memory) -> CoreStep {
        let size = |width| match width {
            Width::Byte => Size::Byte,
            Width::Word => Size::Half,
        };
        let access = match access {
            Access::Read(addr, width) if mem.is_ram(addr) => {
                self.waiting = Some(Waiting::Unwritten(addr, width));
                return CoreStep::Waiting(cycle, Request::Report(FindingKind::UnwrittenMemory, BY));
            }
            Access::Read(addr, width) => IoAccess::Read(addr, size(width)),
            Access::Write(addr, width, value) => IoAccess::Write(addr, size(width), value.into()),
        };
        self.waiting = Some(Waiting::Cpu);
        CoreStep::Waiting(cycle, Request::Access(access))
    }

    /// The next thing the peripherals are to hear of, or what the step
    /// comes to once they have.
    fn next(&mut self) -> CoreStep {
        match self.tell.pop_front() {
            Some(request) => {
                self.waiting = Some(Waiting::Told);
                CoreStep::Waiting(self.cpu.now(), request)
            }
            None => self.then,
        }
    }
}

/// What a memory is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Ram,
    Fram,
}

/// A memory the core reaches at once.
#[derive(Clone, Debug)]
struct Region {
    kind: Kind,
    /// The bit of SYSCFG0 that protects it from writes, or 0.
    protect: u16,
    start: u32,
    bytes: Vec<u8>,
    /// Which bytes hold a known value: in RAM, those written since
    /// power-on, and in FRAM, those loaded.
    known: Vec<bool>,
}

/// The memories of a chip.
#[derive(Clone, Debug)]
pub struct Memory {
    regions: Vec<Region>,
    /// The device descriptors' addresses, which the peripherals answer.
    descriptors: Range<u32>,
}

impl Memory {
    /// The memories of `device`: RAM that nothing has written, and FRAM as
    /// shipped, with the device descriptors at `descriptors`.
    fn new(device: &Description, descriptors: Range<u32>) -> Result<Memory, String> {
        let mut regions = Vec::new();
        for memory in &device.memories {
            let (kind, protect) = match &memory.name[..] {
                "ram" => (Kind::Ram, 0),
                "fram" => (Kind::Fram, syscfg0::PFWP),
                "info" => (Kind::Fram, syscfg0::DFWP),
                name => return Err(format!("its memory {name} has no model")),
            };
            let Some(size) = memory.size else {
                return Err(format!("its memory {} has no size", memory.name));
            };
            let size = size as usize;
            let (bytes, known) = (vec![0; size], vec![false; size]);
            regions.push(Region { kind, protect, start: memory.start, bytes, known });
        }
        Ok(Memory { regions, descriptors })
    }

    /// The memory that has `addr`, and the offset in it.
    fn find(&self, addr: u32) -> Option<(&Region, usize)> {
        self.regions.iter().find_map(|region| {
            let offset = addr.checked_sub(region.start)? as usize;
            (offset < region.bytes.len()).then_some((region, offset))
        })
    }

    /// Like [`Memory::find`], to change it.
    fn find_mut(&mut self, addr: u32) -> Option<(&mut Region, usize)> {
        self.regions.iter_mut().find_map(|region| {
            let offset = addr.checked_sub(region.start)? as usize;
            (offset < region.bytes.len()).then_some((region, offset))
        })
    }

    /// A byte of RAM or FRAM without side effects, for tests and debuggers.
    /// `None` where there is none, or where it holds no known value.
    pub fn peek(&self, addr: u32) -> Option<u8> {
        let (region, offset) = self.find(addr)?;
        region.known[offset].then(|| region.bytes[offset])
    }

    /// Whether `addr` is in RAM.
    fn is_ram(&self, addr: u32) -> bool {
        self.find(addr).is_some_and(|(region, _)| region.kind == Kind::Ram)
    }

    fn is_fram(&self, addr: u32) -> bool {
        self.find(addr).is_some_and(|(region, _)| region.kind == Kind::Fram)
    }

    /// The addresses of `size` from `addr`, if all of them are memory.
    fn span(&self, addr: u32, size: Size) -> Option<Range<u32>> {
        let span = addr..addr.checked_add(size.bytes())?;
        span.clone().all(|addr| self.find(addr).is_some()).then_some(span)
    }

    /// The little-endian value of the known bytes `span`, if all are
    /// known.
    fn value(&self, span: Range<u32>) -> Option<u32> {
        let mut value = 0;
        for (n, addr) in span.enumerate() {
            value |= u32::from(self.peek(addr)?) << (8 * n);
        }
        Some(value)
    }

    /// What an access to `addr` faults with, if it is in a memory without a
    /// model.
    fn left_out(addr: u32) -> Option<ComponentFault> {
        LEFT_OUT.iter().find(|(range, _)| range.contains(&addr)).map(|(_, fault)| fault.clone())
    }

    /// The ranges of the memories, and of those without a model.
    fn taken(&self) -> Vec<Range<u32>> {
        let memories = self.regions.iter().map(|r| r.start..r.start + r.bytes.len() as u32);
        let left_out = LEFT_OUT.iter().map(|(range, _)| range.clone());
        memories.chain(left_out).chain([self.descriptors.clone()]).collect()
    }
}

impl CoreMemory for Memory {
    /// Put the segments into FRAM. A segment that falls on anything else
    /// does not fit.
    fn load(&mut self, segments: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        for segment in segments {
            for (addr, &byte) in (segment.addr..).zip(&segment.data) {
                let out = LoadError::OutOfRange { addr: segment.addr, len: segment.data.len() };
                let Some((region, offset)) = self.find_mut(addr) else { return Err(out) };
                if region.kind == Kind::Ram {
                    return Err(out);
                }
                region.bytes[offset] = byte;
                region.known[offset] = true;
            }
        }
        Ok(())
    }

    /// Nothing has written the RAM.
    fn power_off(&mut self) {
        for region in &mut self.regions {
            if region.kind == Kind::Ram {
                region.bytes.fill(0);
                region.known.fill(false);
            }
        }
    }

    /// The RAM loses its supply in LPM3.5 and LPM4.5. Nothing else asks
    /// anything of the memories.
    fn request(&mut self, request: MemoryRequest) -> Result<(), ComponentFault> {
        let MemoryRequest::PowerOff(addr) = request else {
            return Err(ComponentFault::Unmodelled { what: "a peripheral's request of memory" });
        };
        match self.find_mut(addr) {
            Some((region, _)) if region.kind == Kind::Ram => {
                region.bytes.fill(0);
                region.known.fill(false);
                Ok(())
            }
            _ => Err(ComponentFault::BadDataAddress { addr }),
        }
    }

    /// The MSP430 is little-endian: the byte at `addr` is the least
    /// significant. SLAU445I section 4.3.5. Memory that holds no known value
    /// is left to [`CoreMemory::unclaimed`].
    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        self.value(self.span(addr, size)?)
    }

    /// A debugger writes FRAM too, as a programmer does.
    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        for (n, addr) in self.span(addr, size)?.enumerate() {
            let (region, offset) = self.find_mut(addr).unwrap();
            region.bytes[offset] = (value >> (8 * n)) as u8;
            region.known[offset] = true;
        }
        Some(Ok(()))
    }

    /// No bus master but the core has a model.
    fn master_read(&mut self, addr: u32, size: Size) -> Option<Result<u32, ComponentFault>> {
        self.span(addr, size)?;
        Some(Err(ComponentFault::Unmodelled { what: "a bus master's access to memory" }))
    }

    /// No bus master but the core has a model.
    fn master_write(
        &mut self,
        addr: u32,
        size: Size,
        _: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.span(addr, size)?;
        Some(Err(ComponentFault::Unmodelled { what: "a bus master's access to memory" }))
    }

    /// An access to memory reaches here only where it holds no known
    /// value.
    fn unclaimed(&mut self, access: IoAccess) -> Result<u32, ComponentFault> {
        let addr = access.addr();
        match self.find(addr) {
            Some((Region { kind: Kind::Ram, .. }, _)) => Err(UNWRITTEN_READ),
            Some(_) => Err(UNKNOWN_FRAM),
            None => Err(Memory::left_out(addr).unwrap_or(ComponentFault::BadDataAddress { addr })),
        }
    }
}

/// The core's bus on the chip: memory answers at once, and the rest is
/// left to the chip.
struct ChipBus<'a> {
    mem: &'a mut Memory,
    /// SYSCFG0's PFWP and DFWP.
    protect: u16,
    /// The accesses to FRAM so far.
    fram: u32,
    /// The address in vacant memory that a fetch was from, if one was.
    vacant: Option<u32>,
    /// The address of a stray read outside the memories, if there was one.
    stray: Option<u32>,
}

impl<'a> ChipBus<'a> {
    fn new(mem: &'a mut Memory, chip: &Chip) -> ChipBus<'a> {
        let protect = chip.shared::<Shared>().write_protect;
        ChipBus { mem, protect, fram: 0, vacant: None, stray: None }
    }

    /// Count an access to `region` if it is FRAM.
    fn count(&mut self, kind: Kind) {
        if kind == Kind::Fram {
            self.fram += 1;
        }
    }
}

impl Bus for ChipBus<'_> {
    fn fetch(&mut self, addr: u32) -> Result<Option<u16>, ComponentFault> {
        let Some((region, _)) = self.mem.find(addr) else {
            if addr < PERIPHERALS_END {
                return Ok(None);
            }
            if let Some(fault) = Memory::left_out(addr) {
                return Err(fault);
            }
            if self.mem.descriptors.contains(&addr) {
                return Err(DESCRIPTOR_FETCH);
            }
            self.vacant = Some(addr);
            return Ok(Some(vacant::WORD));
        };
        let kind = region.kind;
        self.count(kind);
        match self.mem.value(addr..addr + 2) {
            Some(word) => Ok(Some(word as u16)),
            None if kind == Kind::Ram => Err(UNWRITTEN_FETCH),
            None => Err(UNKNOWN_FRAM),
        }
    }

    /// A read of RAM that nothing has written is left to the chip too, as
    /// [`Processor::wait`] reports it.
    fn read(&mut self, addr: u32, width: Width) -> Result<Answer<u16>, ComponentFault> {
        let Some((region, _)) = self.mem.find(addr) else { return Ok(Answer::Io) };
        let kind = region.kind;
        self.count(kind);
        match self.mem.value(addr..addr + bytes(width)) {
            Some(value) => Ok(Answer::Now(value as u16)),
            None if kind == Kind::Ram => Ok(Answer::Io),
            None => Err(UNKNOWN_FRAM),
        }
    }

    fn peek(&self, addr: u32) -> Option<u16> {
        self.mem.value(addr..addr + 2).map(|word| word as u16)
    }

    /// A stray read of memory costs what a read does, whatever the memory
    /// holds, as its value goes nowhere. One of anything else is a read that
    /// the peripherals, or vacant memory, hear of after the step.
    fn stray_read(&mut self, addr: u32) -> Result<(), ComponentFault> {
        if let Some((region, _)) = self.mem.find(addr) {
            let kind = region.kind;
            self.count(kind);
            return Ok(());
        }
        if let Some(fault) = Memory::left_out(addr) {
            return Err(fault);
        }
        self.stray = Some(addr);
        Ok(())
    }

    fn write(&mut self, addr: u32, width: Width, value: u16) -> Result<Answer<()>, ComponentFault> {
        let Some((region, offset)) = self.mem.find_mut(addr) else { return Ok(Answer::Io) };
        if region.protect & self.protect != 0 {
            return Err(PROTECTED_WRITE);
        }
        let kind = region.kind;
        for (n, byte) in value.to_le_bytes().into_iter().take(bytes(width) as usize).enumerate() {
            region.bytes[offset + n] = byte;
            region.known[offset + n] = true;
        }
        self.count(kind);
        Ok(Answer::Now(()))
    }
}

/// The bytes of an access of `width`.
fn bytes(width: Width) -> u32 {
    match width {
        Width::Byte => 1,
        Width::Word => 2,
    }
}

/// The DCORSELs' nominal frequencies in MHz, as the parameters of the DCO's
/// frequencies name them.
const DCO_MHZ: [u32; 6] = [1, 2, 4, 8, 12, 16];

/// The clock system of `device`, with its oscillators' frequencies, the
/// FLL's lock time and the DCO's frequencies as `params` choose them, those
/// in `dco` replacing them.
fn clock_system(
    device: &Description,
    params: &Params,
    dco: &[(usize, usize, Taps)],
    sim: &Builder,
) -> Result<Cs, String> {
    let Some(description) = device.peripherals.iter().find(|p| p.kind == "cs") else {
        return Err("it has no clock system".to_owned());
    };
    let component = sim.component();
    let parameter = |symbol: &str| {
        let parameter = device.parameter(symbol).filter(|parameter| parameter.checked);
        parameter.ok_or(format!("its description needs a checked parameter {symbol}"))
    };
    let hz = |symbol: &str| {
        Ok::<_, String>(parameter(symbol)?.frequency_in(params, sim, component)?.as_hz())
    };
    let oscillators = (hz("fREFO")?, hz("fVLO")?, hz("fMODOSC")?);
    let lock = parameter("tFLL,lock")?.time_in(params, sim, component)?;
    let mut curves: Curves = [[None; 8]; 6];
    for (range, mhz) in DCO_MHZ.iter().enumerate() {
        for trim in [0, 7] {
            let tap = |tap| hz(&format!("fDCO,{mhz}MHz(DCOFTRIM={trim},DCO={tap})"));
            curves[range][trim] = Some(Taps { lowest: tap(0)?, highest: tap(511)? });
        }
    }
    for &(range, trim, taps) in dco {
        curves[range][trim] = Some(taps);
    }
    Cs::new(description, oscillators, lock, curves)
}

/// The functions of the pins that models have: each timer's outputs, on a
/// net of its own that the port of the pin drives the pin from, and its
/// capture inputs, and each eUSCI's SPI signals, whose UCxSTE is an input
/// only, with eUSCI_A's TXD and RXD.
fn functions(device: &Description, sim: &mut Builder) -> Functions {
    let mut functions = Functions::default();
    let timers =
        device.peripherals.iter().filter(|p| matches!(&p.kind[..], "timer_a3" | "timer_a2"));
    for peripheral in timers {
        let name = &peripheral.name;
        for x in 0..timer_a::blocks(peripheral) {
            let output = format!("{name}.OUT{x}");
            functions.outputs.insert(output.clone(), sim.net_add(output));
            functions.inputs.insert(format!("{name}.CCI{x}A"));
            functions.inputs.insert(format!("{name}.CCI{x}B"));
        }
        functions.inputs.extend(["CLK", "INCLK"].map(|signal| format!("{name}.{signal}")));
    }
    for peripheral in device.peripherals.iter().filter(|p| p.kind == "adc") {
        let name = &peripheral.name;
        for pad in &device.pads {
            let of_adc = |f: &&Function| f.peripheral.as_ref() == Some(name);
            let signals: Vec<&str> =
                pad.functions.iter().filter(of_adc).map(|f| &f.signal[..]).collect();
            let Some(input) = signals.iter().find(|signal| signal.starts_with('A')) else {
                continue;
            };
            let net = sim.net_add(format!("{name}.{input}.AE"));
            for signal in signals {
                functions.analog.insert(format!("{name}.{signal}"), net);
            }
        }
    }
    for peripheral in device.peripherals.iter().filter(|p| p.kind.starts_with("eusci")) {
        let name = &peripheral.name;
        let (mut outputs, mut inputs) = (vec!["SIMO", "SOMI", "CLK"], vec!["SIMO", "SOMI", "CLK"]);
        inputs.push("STE");
        if peripheral.kind == "eusci_a" {
            outputs.push("TXD");
            inputs.push("RXD");
        } else {
            outputs.extend(["SCL", "SDA"]);
            inputs.extend(["SCL", "SDA"]);
        }
        for output in outputs.into_iter().map(|signal| format!("{name}.{signal}")) {
            functions.outputs.insert(output.clone(), sim.net_add(output));
        }
        functions.inputs.extend(inputs.into_iter().map(|signal| format!("{name}.{signal}")));
    }
    functions
}

/// The drivers of the analog enables of `device`'s ADC in `functions`, each
/// with the bit of ADCPCTLx in SYSCFG2 of its input: that of Ax is bit x.
fn adc_enables(
    device: &Description,
    functions: &Functions,
    sim: &mut Builder,
) -> Vec<(u16, DriverId)> {
    let Some(adc) = device.peripherals.iter().find(|p| p.kind == "adc") else { return Vec::new() };
    let input = |x: u16| functions.analog.get(&format!("{}.A{x}", adc.name)).map(|&net| (x, net));
    let inputs: Vec<(u16, NetId)> = (0..16).filter_map(input).collect();
    inputs.into_iter().map(|(x, net)| (1 << x, sim.driver_add(net, INTERNAL))).collect()
}

/// The fastest clock that a peripheral of `device` may count at a pin: the
/// maximum of its description's checked parameter `symbol`.
fn pin_limit(device: &Description, symbol: &str) -> Result<Limit, String> {
    let parameter = device.parameter(symbol).filter(|parameter| parameter.checked);
    let maximum =
        parameter.and_then(microsim_desc::Parameter::frequency).and_then(|limits| limits.maximum);
    let needs = || {
        format!("its description needs a checked parameter {symbol}, a frequency with a maximum")
    };
    maximum.map(Limit::Fixed).ok_or_else(needs)
}

/// The timer `peripheral` of `device`, which drives its outputs' nets in
/// `functions` and reads its capture inputs and TACLK from `pins`. The inputs
/// that SLASE59F tables 6-11 to 6-14 connect inside the chip, to the RTC and
/// to another timer's outputs, have no model.
fn timer(
    device: &Description,
    peripheral: &PeripheralDescription,
    (pins, functions): (&Pins, &Functions),
    sim: &mut Builder,
) -> Result<timer_a::Timer<Shared>, String> {
    let name = &peripheral.name;
    let outputs = (0..timer_a::blocks(peripheral))
        .map(|x| sim.driver_add(functions.outputs[&format!("{name}.OUT{x}")], INTERNAL))
        .collect();
    let limit = pin_limit(device, "fTA")?;
    timer_a::new::<Shared>(device, peripheral, (pins, &BTreeMap::new()), (outputs, limit))
}

/// Add the eUSCI `peripheral` of `device`, A or B, to `peripherals`: it
/// drives the nets of its outputs in `functions` and reads its inputs from
/// `pins`.
fn eusci_push(
    device: &Description,
    peripheral: &PeripheralDescription,
    (pins, functions): (&Pins, &Functions),
    peripherals: &mut Peripherals,
    sim: &mut Builder,
) -> Result<PeripheralId, String> {
    let name = &peripheral.name;
    let drivers = spi_drivers(name, functions, sim);
    if peripheral.kind == "eusci_b" {
        let net = |signal| functions.outputs[&format!("{name}.{signal}")];
        let [scl, sda] = ["SCL", "SDA"].map(|signal| sim.driver_add(net(signal), INTERNAL));
        let i2c = i2c::Drivers { scl, sda };
        let limit = pin_limit(device, "feUSCI(I2C)")?;
        let new = fr2xx::eusci_b::new(device, peripheral, pins, (drivers, limit), i2c)?;
        return Ok(peripherals.push(name, new));
    }
    let txd = functions.outputs[&format!("{name}.TXD")];
    let driver = sim.driver_add(txd, INTERNAL);
    let limit = pin_limit(device, "feUSCI(UART)")?;
    let new = fr2xx::eusci_a::new(device, peripheral, pins, (txd, driver), (drivers, limit))?;
    Ok(peripherals.push(name, new))
}

/// The drivers of the SPI outputs of the eUSCI `name`, on their nets in
/// `functions`.
fn spi_drivers(name: &str, functions: &Functions, sim: &mut Builder) -> spi::Drivers {
    let net = |signal| functions.outputs[&format!("{name}.{signal}")];
    let [clk, simo, somi] =
        ["CLK", "SIMO", "SOMI"].map(|signal| sim.driver_add(net(signal), INTERNAL));
    spi::Drivers { clk, simo, somi }
}

/// RST/NMI of `device`, among `pins`, with its pull resistor, which pulls
/// up after power-on as SFRRPCR's reset value has it, through what
/// `pad_drivers` give its pad.
fn rst(
    device: &Description,
    (pins, pad_drivers): (&Pins, &PadDrivers),
    sim: &mut Builder,
) -> Result<Rst, String> {
    let Some(pad) = device.pads.iter().find(|pad| is_rst(pad)) else {
        return Err("it has no RST/NMI".to_owned());
    };
    let Some(&pin) = pins.get(&pad.name) else {
        return Err("its package bonds no RST/NMI pin".to_owned());
    };
    let sfr = device.peripherals.iter().find(|p| p.kind == "sfr");
    let sfrrpcr = sfr.and_then(|sfr| sfr.registers.iter().find(|r| r.name == "SFRRPCR"));
    let Some(sfrrpcr) = sfrrpcr else { return Err("its SFRs have no SFRRPCR".to_owned()) };
    let pull = sim.driver_add(pin.net, pad_drivers.of(&pad.name));
    Ok(Rst { pin, pull, sfrrpcr: sfrrpcr.address })
}

/// The reset logic of `device`, with RST/NMI `rst`, whose pull resistor
/// pulls as SFRRPCR in `shared` has it, and the wake-up net `wake` of LPM3.5
/// and LPM4.5. Power-on holds the chip unless `skip_start_up`.
fn reset_logic(
    device: &Description,
    (params, skip_start_up): (&Params, bool),
    (rst, shared): (Rst, &Shared),
    wake: NetId,
    sim: &mut Builder,
) -> Result<Async<fr2xx::reset::Logic>, String> {
    let delay = fr2xx::reset::delay(device, params, sim, sim.component())?;
    let shortest = crate::reset::shortest_pulse(device, "tRESET")?;
    let ram = device.memories.iter().find(|memory| memory.name == "ram");
    let Some(ram) = ram.map(|memory| memory.start) else { return Err("it has no RAM".to_owned()) };
    let wake = fr2xx::reset::wake(device, params, (sim, sim.component()), (wake, ram))?;
    let pulled = fr2xx::reset::pull(shared.sfr[RPCR]);
    let now = sim.now();
    sim.nets_mut().drive(rst.pull, pulled, now);
    Ok(fr2xx::reset::new((delay, !skip_start_up), rst, shortest, pulled, wake))
}

/// What the peripherals of a chip are built with.
struct Parts<'a> {
    device: &'a Description,
    /// What the peripherals share at first.
    shared: &'a Shared,
    pins: &'a Pins,
    functions: &'a Functions,
    pad_drivers: &'a PadDrivers,
    /// PMM.LOCKLPM5's net, and the PMM's driver of it.
    lock: (NetId, DriverId),
    /// PMM.EXTREFEN's net, and the PMM's driver of it.
    extref: (NetId, DriverId),
    /// PMM.WAKE's net, on which the ports and the RTC wake the chip from
    /// LPM3.5 and LPM4.5.
    wake: NetId,
    rails: Rails,
    /// This chip's tSETTLE(REF), and what the ADC needs of the description.
    analog: (Time, &'a adc::Params),
}

/// Add the peripheral `peripheral` of `parts.device` to `peripherals`, one
/// that needs no more than `parts`, or one without a model.
fn peripheral_push(
    peripheral: &PeripheralDescription,
    parts: &Parts,
    peripherals: &mut Peripherals,
    sim: &mut Builder,
) -> Result<PeripheralId, String> {
    let Parts { device, shared, pins, functions, lock: (lock, lock_driver), wake, .. } = *parts;
    let (name, base) = (&peripheral.name, peripheral.base.unwrap_or(0));
    Ok(match &peripheral.kind[..] {
        "port" | "port_no_interrupt" => {
            let wired = (pins, Some(port::Lock { net: lock, wake }));
            let new =
                port::new::<Shared>(device, peripheral, wired, functions, parts.pad_drivers, sim);
            peripherals.push(name, new?)
        }
        "adc" => peripherals.push(name, adc(peripheral, parts, sim)?),
        "sfr" => peripherals.push(name, Sfr::new(device, base, shared)?),
        "wdt_a" => peripherals.push(name, fr2xx::wdt::new(base)),
        "sys" => peripherals.push(name, Sys::new(peripheral, adc_enables(device, functions, sim))?),
        "pmm" => {
            let drivers = (lock_driver, parts.extref.1);
            peripherals.push(name, Pmm::new(base, drivers, parts.analog.0))
        }
        "bakmem" => peripherals.push(name, Bakmem::new(peripheral)?),
        "frctl" => peripherals.push(name, Frctl::new(base)),
        "crc" => peripherals.push(name, Crc::new(base)),
        "mpy32" => peripherals.push(name, Mpy32::new(base)),
        "rtc" => {
            let wake = sim.driver_add(wake, INTERNAL);
            peripherals.push(name, fr2xx::rtc::new(peripheral, (lock, wake))?)
        }
        _ => peripherals.push(name, Unmodelled::new(peripheral)),
    })
}

/// The ADC `peripheral` of `parts.device`, which reads the pins of its
/// channels and references in `parts.pins` against `parts.rails`, with the
/// nets of their analog enables in `parts.functions`.
fn adc(
    peripheral: &PeripheralDescription,
    parts: &Parts,
    sim: &mut Builder,
) -> Result<adc::Adc, String> {
    let name = &peripheral.name;
    let input = |signal: &str| {
        let carries = |f: &Function| f.peripheral.as_deref() == Some(name) && f.signal == signal;
        let pad = parts.device.pads.iter().find(|pad| pad.functions.iter().any(carries))?;
        let pin = parts.pins.get(&pad.name)?;
        let enable = *parts.functions.analog.get(&format!("{name}.{signal}"))?;
        Some(adc::Input { pin: pin.net, enable })
    };
    let channels = std::array::from_fn(|x| input(&format!("A{x}")));
    let (veref_plus, veref_minus) = (input("VEREF+"), input("VEREF-"));
    let vref_output = vref_output(parts, sim);
    let wiring = adc::Wiring { channels, veref_plus, veref_minus, vref_output, rails: parts.rails };
    adc::new(peripheral, wiring, parts.analog.1.clone())
}

/// The output of the 1.2-V reference, `PMM.VREF+`, at the pad that carries
/// it, which the ADC drives while A4's analog enable is set: the pad of A4,
/// SLASE59F section 6.10.1.
fn vref_output(parts: &Parts, sim: &mut Builder) -> Option<adc::Output> {
    let carries = |f: &Function| f.peripheral.as_deref() == Some("PMM") && f.signal == "VREF+";
    let pad = parts.device.pads.iter().find(|pad| pad.functions.iter().any(carries))?;
    let net = parts.pins.get(&pad.name)?.net;
    let adc = parts.device.peripherals.iter().find(|p| p.kind == "adc")?;
    let enable = *parts.functions.analog.get(&format!("{}.A4", adc.name))?;
    let driver = sim.driver_add(net, adc::VREF_OUTPUT);
    sim.push_pull(driver, "VREF+");
    Some(adc::Output { driver, enable, extref: parts.extref.0 })
}

/// This chip's tSETTLE(REF), and what the ADC needs: the parameters of
/// `device` as `params` choose them, and the temperature that its sensor
/// reads.
fn analog(
    device: &Description,
    params: &Params,
    temperature: Option<Measured<f64>>,
    sim: &Builder,
) -> Result<(Time, adc::Params), String> {
    let component = sim.component();
    let parameter = |symbol: &str| {
        let parameter = device.parameter(symbol).filter(|parameter| parameter.checked);
        parameter.ok_or(format!("its description needs a checked parameter {symbol}"))
    };
    let limits = |symbol: &str| {
        let limits = parameter(symbol)?.time();
        limits.ok_or(format!("its parameter {symbol} needs to be a time"))
    };
    let settle = parameter("tSETTLE(REF)")?.time_in(params, sim, component)?;
    let longest = limits("tSETTLE(REF)")?.maximum.ok_or("tSETTLE(REF) needs a maximum")?;
    let least = limits("tSENSOR(sample)")?.minimum.ok_or("tSENSOR(sample) needs a minimum")?;
    let vref = parameter("VREF(1.5V)")?.voltage_in(params, sim, component)?.as_volts();
    let vref_plus = parameter("VREF+")?.voltage_in(params, sim, component)?.as_volts();
    let adc = adc::Params {
        vref,
        settle: longest,
        sensor_sample: least,
        ready: settle,
        vref_plus,
        temperature,
    };
    Ok((settle, adc))
}

/// Have the peripheral `id` answer every address of `range`, and give it.
fn claim_all(id: PeripheralId, range: Range<u32>, map: &mut AddressMap) -> Range<u32> {
    map.claim(range.start, range.end - 1, id);
    range
}

/// Put the peripherals of `device` that count in clock domains of their own
/// in `chip`: the watchdog, the timers, the RTC, the ADC and eUSCI, whose
/// domains follow MCLK until they count a clock, see [`crate::bcs::Counting`].
/// The chip has a peripheral for each of the description's, in its order.
fn counters_place(device: &Description, chip: &mut Chip) {
    for (index, peripheral) in device.peripherals.iter().enumerate() {
        if matches!(
            &peripheral.kind[..],
            "wdt_a" | "timer_a3" | "timer_a2" | "eusci_a" | "eusci_b" | "rtc" | "adc"
        ) {
            let domain = chip.oscillator_add_following();
            chip.place(PeripheralId::from_index(index), domain);
        }
    }
}

/// The vector of `device`'s system NMI, SYS's.
fn system_nmi(device: &Description) -> Option<u32> {
    let sys = device.peripherals.iter().find(|p| p.kind == "sys")?;
    sys.interrupts.iter().find(|i| i.name == "system_nmi").map(|i| i.number)
}

/// The conditions of errata that the chip meets as its clocks and its FRAM
/// controller are, see [`errata`].
#[derive(Clone, Copy, Debug)]
struct Errata {
    /// The names of those that an entry to LPM3 or LPM4 meets, with an
    /// interrupt requested.
    sleep: [Option<&'static str>; 2],
    /// GC4's, which an instruction fetched from FRAM meets.
    gc4: bool,
    /// GC5's, which a wake-up from LPM1 to LPM4 meets.
    gc5: bool,
}

/// SR's bits of LPM3, CPUOFF, SCG0 and SCG1, which LPM4 has too. SLAU445I
/// table 1-2.
const LPM3: u16 = flag::CPUOFF | flag::SCG0 | flag::SCG1;

/// SR's bits that LPM1 to LPM4 set beyond LPM0's CPUOFF. SLAU445I table 1-2.
const LPM1_TO_LPM4: u16 = flag::SCG0 | flag::SCG1;

/// The fastest MCLK at which GC4 does not apply, in Hz.
const GC4_HZ: u64 = 12_000_000;

/// The errata that an entry from active mode to LPM3 or LPM4 meets the
/// conditions of, on `chip` as its clocks are, if an interrupt is requested
/// "at the same time". SLAZ664S gives both as a lockup that may happen:
///
/// - CS13, "if DCO frequency is above 2 MHz", which the model takes as a range
///   of DCORSEL above 2 MHz, as the 2^21 Hz DCOCLK after a PUC is DCORSEL's 2
///   MHz.
/// - PMM32's second condition: "Neither MODCLK nor SMCLK are running" and
///   "SMCLK is configured with a different frequency than MCLK". No peripheral
///   with a model runs MODCLK. Its first, a request of MODCLK as the chip
///   enters the mode, does not arise for the same reason.
///
/// The request is the one that the instruction which enters the mode starts
/// with, as at the exit of a handler while another interrupt is pending. One
/// that comes during that instruction is not caught.
///
/// SLAZ664S gives two more for GCCTL0's bits, as bit errors in FRAM that do
/// not exist:
///
/// - GC4, "During execution from FRAM" with UBDRSTEN set, if "MCLK is sourced
///   from DCO frequency of 16 MHz" or from a source "above 12 MHz", which the
///   model takes as MCLK above 12 MHz, as its workaround to "Set the MCLK to
///   maximum 12MHz" does. Its PUC "will not be recognized by the SYSRSTIV
///   register".
/// - GC5, "after wakeup from LPM1/2/3/4" with UBDRSTEN, UBDIE or CBDIE set.
fn errata(chip: &Chip) -> Errata {
    let shared = chip.shared::<Shared>();
    let clocks = &shared.clocks;
    let cs13 = clocks.dco_nominal > 2_000_000;
    let pmm32 = !clocks.smclk_requested() && clocks.smclk.hz != chip.clock().hz();
    Errata {
        sleep: [cs13.then_some("SLAZ664S CS13"), pmm32.then_some("SLAZ664S PMM32")],
        gc4: shared.ecc & gcctl0::UBDRSTEN != 0 && chip.clock().hz() > GC4_HZ,
        gc5: shared.ecc != 0,
    }
}

/// Whether a blank chip built from `config` enters LPM4. SLAU445I section
/// 1.2.1 says that "the device automatically enters operating mode LPM4".
/// SLAZ664S BSL18 says instead that an empty reset vector "should invoke the
/// BSL, but it does not on affected devices", the MSP430FR2433's revision A.
/// The model follows the errata: only a chip that BSL18 affects sleeps.
fn blank_sleeps(config: &Config) -> bool {
    config.device.name == "MSP430FR2433" && config.is_revision(&["A"])
}

/// The vectors of `device`'s NMIs, which GIE does not mask: SYS's, which
/// collects their sources. SLAU445I section 1.3.1.
fn nonmaskable(device: &Description) -> u64 {
    let sys = device.peripherals.iter().filter(|p| p.kind == "sys");
    sys.flat_map(|sys| &sys.interrupts).fold(0, |mask, interrupt| mask | 1 << interrupt.number)
}

impl Core for Processor {
    type Memory = Memory;
    type Config = Config;

    /// The supply pins of the part's package. Without a part, which the
    /// chip is not built without, there are none.
    fn supplies(config: &Config) -> Vec<SupplyPin> {
        let part = config.part.as_deref().and_then(|part| config.device.part(part));
        part.map_or_else(Vec::new, |part| config.device.supply_pins_of(part))
    }

    /// CPUOFF stops MCLK, and SCG1 stops SMCLK. LPM2 to LPM4 have both set.
    /// SLAU445I table 1-2.
    fn stops_clock(mode: u32) -> bool {
        let both = u32::from(flag::CPUOFF | flag::SCG1) >> 4;
        mode & both == both
    }

    fn build(sim: &mut Builder, config: Config, wiring: Wiring) -> Result<Mcu, BuildError> {
        let blank_sleeps = blank_sleeps(&config);
        let revision = config.revision.as_ref().map(|revision| revision.number);
        let Config {
            device, part, params, skip_start_up, descriptors: unit, temperature, dco, ..
        } = config;
        let (part, package) = package(device, part.as_deref())
            .map_err(|why| BuildError::Config { chip: device.name.clone(), why })?;
        let refuse = |why: String| BuildError::Config { chip: part.to_owned(), why };
        let rails =
            wiring.rails.ok_or_else(|| refuse("it is built without its rails".to_owned()))?;
        let pins = pin_nets(device, (part, package, true), &wiring.pads, rails, sim)
            .map_err(BuildError::NoSuchPad)?;
        let pad_drivers = pad_drivers(device, &params, sim).map_err(refuse)?;
        let rst = rst(device, (&pins, &pad_drivers), sim).map_err(refuse)?;
        let functions = functions(device, sim);
        let lock = sim.net_add("PMM.LOCKLPM5");
        let lock_driver = sim.driver_add(lock, INTERNAL);
        let extref = sim.net_add("PMM.EXTREFEN");
        let extref = (extref, sim.driver_add(extref, INTERNAL));
        let wake = sim.net_add("PMM.WAKE");
        let cs = clock_system(device, &params, &dco, sim).map_err(refuse)?;
        let shared = Shared::new(device, cs.clocks()).map_err(refuse)?;
        let mclk = cs.reset_hz();
        let mut cs = Some(cs);
        let (mut peripherals, mut map) = (Peripherals::new(), AddressMap::new());
        let mut descriptors = 0..0;
        let lock = (lock, lock_driver);
        let (settle, adc) = analog(device, &params, temperature, sim).map_err(refuse)?;
        let parts = Parts {
            device,
            shared: &shared,
            pins: &pins,
            functions: &functions,
            pad_drivers: &pad_drivers,
            lock,
            extref,
            wake,
            rails,
            analog: (settle, &adc),
        };
        for peripheral in &device.peripherals {
            let name = &peripheral.name;
            if peripheral.kind == "tlv" {
                let tlv = Tlv::new(peripheral, revision, &unit).map_err(refuse)?;
                descriptors = claim_all(peripherals.push(name, tlv.clone()), tlv.range(), &mut map);
                continue;
            }
            let id = match &peripheral.kind[..] {
                "timer_a3" | "timer_a2" => {
                    let new = timer(device, peripheral, (&pins, &functions), sim);
                    peripherals.push(name, new.map_err(refuse)?)
                }
                "eusci_a" | "eusci_b" => {
                    let wired = (&pins, &functions);
                    eusci_push(device, peripheral, wired, &mut peripherals, sim).map_err(refuse)?
                }
                "cs" => match cs.take() {
                    Some(cs) => peripherals.push(name, cs),
                    None => return Err(refuse("it has more than one clock system".to_owned())),
                },
                _ => peripheral_push(peripheral, &parts, &mut peripherals, sim).map_err(refuse)?,
            };
            // SFRRPCR is the reset logic's.
            let claimed = peripheral.registers.iter().filter(|r| r.address != rst.sfrrpcr);
            for register in claimed {
                map.claim(register.address, register.address + register.size / 8 - 1, id);
            }
        }
        let logic = reset_logic(device, (&params, skip_start_up), (rst, &shared), wake, sim);
        let id = peripherals.push("RESET", logic.map_err(refuse)?);
        map.claim(rst.sfrrpcr, rst.sfrrpcr + 1, id);
        let memory = Memory::new(device, descriptors).map_err(refuse)?;
        let id = peripherals.push("VACANT", Vacant);
        for range in vacant::ranges(PERIPHERALS_END, memory.taken()) {
            map.claim(range.start, range.end - 1, id);
        }
        let shared = SharedState::new(shared);
        let mut chip = Chip::new(Io::new(peripherals, map), mclk).with_shared(shared);
        counters_place(device, &mut chip);
        let processor = Processor::new(nonmaskable(device), system_nmi(device), blank_sleeps);
        Ok(Machine::new(part, processor, memory, chip, nets(&pins)))
    }

    fn now(&self) -> u64 {
        self.cpu.now()
    }

    /// The peripherals reset with the core, so they hear of no low-power
    /// mode.
    fn reset(&mut self, _: &mut Memory) {
        self.waiting = None;
        self.tell.clear();
        self.low_power = 0;
        self.handling.clear();
        self.returned = None;
        self.one_instruction = false;
        self.cpu.reset();
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        // The chip's lines end at 63.
        let lines = lines.low();
        self.check_returned(lines)?;
        self.cpu.requests_set(self.requests(lines));
        self.requested = lines != 0;
        let before = self.cpu.registers();
        let mut bus = ChipBus::new(mem, chip);
        let step = self.cpu.step(&mut bus)?;
        self.one_instruction = false;
        let waits = self.wait_states(step, bus.fram, chip)?;
        self.told_reads([bus.vacant, bus.stray]);
        self.stepped(step, Some(before), (waits, errata(chip)), mem)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        let answer = match self.waiting.take().expect("the core waits for the chip") {
            Waiting::Told => return answer.map(|_| self.next()),
            Waiting::Cpu => answer.map(|value| value as u16),
            Waiting::Unwritten(addr, width) => answer.map(|_| {
                let at = |addr| mem.find(addr).map_or(0, |(region, offset)| region.bytes[offset]);
                (0..bytes(width)).fold(0, |value, n| value | u16::from(at(addr + n)) << (8 * n))
            }),
        };
        let mut bus = ChipBus::new(mem, chip);
        let step = self.cpu.resume(&mut bus, answer)?;
        let waits = self.wait_states(step, bus.fram, chip)?;
        self.told_reads([bus.vacant, bus.stray]);
        self.stepped(step, None, (waits, errata(chip)), mem)
    }

    /// An NMI that the core returned from to sleep, and that is not
    /// requested as it sleeps, is over.
    fn has_work(&mut self, lines: &Lines) -> bool {
        let lines = lines.low();
        self.one_instruction = false;
        if self.returned.is_some_and(|vector| lines & 1 << vector == 0) {
            self.returned = None;
        }
        self.cpu.requests_set(self.requests(lines));
        self.cpu.next_interrupt().is_some()
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cpu.skip_until(cycle);
    }
}

#[cfg(test)]
pub(crate) mod tests;
