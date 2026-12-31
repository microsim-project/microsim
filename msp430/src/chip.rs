//! An MSP430G2xx chip: the core, its memories and its peripherals, built
//! from its description.
//!
//! # Memories
//!
//! RAM, flash and the information memory are where the description puts them,
//! and the core reaches them at once. SRAM holds no known value at power-on, so
//! a read of RAM that nothing has written is a finding, and so is a fetch from
//! it a fault. Main flash is erased, and erased flash reads as 0FFh, SLAU144K
//! section 7.3.2. The information memory holds what each chip was shipped with:
//! segment A its own calibration data, SLAS735J "Flash Memory", which the chip
//! is built with, and segments B to D what SLAS735J does not say. So a read of
//! what it is not built with faults until firmware is loaded or written there.
//! A firmware image goes into flash and the information memory, as a programmer
//! puts it. The core's writes to either go to the flash controller, which
//! writes and erases them. The ADC10's data transfer controller writes RAM.
//! While its BUSY is set, an instruction fetched from either is 3FFFh, JMP $, a
//! read faults, and interrupts are held off, SLAU144K section 7.3.4.
//!
//! An instruction fetch from an address with nothing there causes a PUC, as
//! one from the peripherals' addresses does, SLAS735J table 5, note 1.
//!
//! # Pins
//!
//! A chip is built as one of its parts, see [`Config::part`], whose package
//! bonds some of the ports' pads to pins. Each such pad has a net, named like
//! `P1.3`.
//!
//! # Peripherals
//!
//! Each register of the description is on the bus at its address. Those of a
//! peripheral with a model work, and touching any other faults, naming the
//! register. Touching an address of the peripherals with no register faults
//! with the address. The SFRs are what the peripherals share. The ports, the
//! basic clock module+, the WDT+, the flash controller, Timer_A, USCI_A0 in
//! UART and SPI mode, USCI_B0 in SPI and I2C mode, the ADC10 and Comparator_A+
//! have models. A pin that the analog enable of the ADC10 or Comparator_A+
//! takes is theirs, and its port leaves it.
//!
//! Each write of the ADC10's data transfer controller halts the CPU for a
//! cycle of MCLK, if it is active, SLAU144K section 22.2.7: the core skips
//! that cycle before its next instruction.
//!
//! The peripherals request vector n on line n, and hear when the core
//! enters its handler. Vector 30, the NMI's, is non-maskable, and the others
//! are maskable, SLAU144K section 2.2 and table 2-1.
//!
//! # Low-power modes
//!
//! The peripherals hear of each change of SR's CPUOFF, OSCOFF, SCG0 and
//! SCG1 as a sleep mode, those four bits shifted down to bits 3:0: with
//! [`Request::Sleep`]`(None)` when all are clear. Which clocks the bits
//! stop is the basic clock module's. A reset vector of 0FFFFh puts the CPU
//! into LPM4, which has all four set, SLAS735J "Interrupt Vector
//! Addresses".
//!
//! LPM3 and LPM4 turn the DCO off, as CPUOFF, SCG1 and SCG0 leave nothing that
//! requests it. An interrupt that wakes the CPU then is taken once the CPU has
//! woken, SLAS735J's tCPU,LPM3/4: a cycle of MCLK after the DCO's wake-up time,
//! which the basic clock module gives, if MCLK runs from the DCO.
//!
//! # Clock and reset
//!
//! The chip's clock is MCLK. It starts from the DCO at fDCO(7,3), which
//! SLAS735J gives only as 0.80 to 1.50 MHz, with no typical value. It is the
//! parameter fDCO(7,3) of the chip's description, so it lies anywhere in that
//! range unless set, see [`Config::param`]. LFXT1 runs from the crystal on the
//! nets of XIN and XOUT, if the board has one. The chip stays in reset for
//! td(BOR) after power-on, and while RST/NMI is low in reset mode. RST/NMI has
//! no pull-up of its own, so a board leaves it open only at the cost of a
//! finding.

use std::collections::{BTreeMap, VecDeque};
use std::ops::Range;

use microsim_core::chip::{
    BuildError, Chip, Core, Io, IoAccess, Machine, Memory as CoreMemory, Request, SharedState,
    Step as CoreStep, SupplyPin, Wiring, oscillator,
};
use microsim_core::param::{Limits, Param, Parameter, Params};
use microsim_core::part::SetupError;
use microsim_core::peripheral::task::Async;
use microsim_core::peripheral::{AddressMap, MemoryRequest, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{NetId, Rails};
use microsim_core::sim::{Builder, Measured, Sim, Time};
use microsim_core::units::{Frequency, Ratio};
use microsim_core::{ComponentFault, ComponentId, FindingKind, Lines};
use microsim_desc::{
    Chip as Description, Function, Pad, PadDrivers, Peripheral as PeripheralDescription,
    Thresholds, param_set,
};
use microsim_loader::{LoadError, Segment};

use crate::bcs::{Bcs, Calibrated, Clocks, Dco, bcsctl1, mode};
use crate::pin_clock::Limit;
use crate::pins::{INTERNAL, nets, package, pad_drivers, pads, pin_nets, rst_pin};
use crate::port::{Functions, Pin, PinOscillator, Pins};
use crate::sfr::{Owner, Sfr, Shared};
use crate::tlv::{self, Adc10Calibration};
use crate::unmodelled::Unmodelled;
use crate::{
    Access, Answer, Bus, Cpu, Registers, Requests, Step, Width, adc10, comp_a, flag, flash, i2c,
    pin_osc, port, reset, spi, timer_a, usci_a, usci_b, wdt,
};

/// An MSP430G2xx chip in a simulation.
pub type Mcu = Machine<Processor>;

/// An MSP430G2xx chip in a simulation of its own.
pub type Standalone = microsim_core::chip::Standalone<Processor>;

/// The owners of SFR bits that have models.
const MODELLED: &[Owner] = &[Owner::Bcs, Owner::Wdt, Owner::Flash, Owner::UsciA0, Owner::UsciB0];

/// What findings of the core name as having noticed them.
const BY: &str = "the MSP430 core";

/// The vector of the NMI, the oscillator fault and the flash access
/// violation, which GIE does not mask. SLAU144K table 2-1.
const NMI: u32 = 30;

/// The bits of SR that select a low-power mode. SLAU144K section 2.3.
const LOW_POWER: u16 = flag::CPUOFF | flag::OSCOFF | flag::SCG0 | flag::SCG1;

/// What the core asks for when a fetch causes a PUC.
const PUC: &str = "a PUC by an instruction fetch from the peripherals' addresses or from an \
                   address with nothing there";

/// What a read of the information memory faults with before firmware is
/// loaded there.
const UNKNOWN_INFO: ComponentFault = ComponentFault::Undefined {
    what: "a read of information memory that nothing has written, which holds what the chip \
           was shipped with",
};

/// What the flash gives for an instruction fetch while BUSY: JMP $.
/// SLAU144K table 7-3.
const JMP_SELF: u16 = 0x3FFF;

/// What a read of flash while BUSY faults with.
const BUSY_READ: ComponentFault = ComponentFault::Undefined {
    what: "a read of flash while BUSY, which SLAU144K table 7-3 says reads 3FFFh and section \
           7.3.4 says has an unpredictable result",
};

/// What an instruction fetch from flash during a block write faults with.
const BLOCK_FETCH: ComponentFault = ComponentFault::Undefined {
    what: "an instruction fetched from flash during a block write, for which SLAU144K table \
           7-3 gives no instruction",
};

/// What a fetch from RAM that nothing has written faults with.
const UNWRITTEN_FETCH: ComponentFault =
    ComponentFault::Undefined { what: "an instruction fetched from RAM that nothing has written" };

/// What a read of RAM that nothing has written faults with, where it is
/// not the core's.
const UNWRITTEN_READ: ComponentFault =
    ComponentFault::Undefined { what: "a read of RAM that nothing has written" };

/// What an MSP430G2xx chip is built from: the chip, as its description gives
/// it, how long it stays in reset after power-on, and its oscillators.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Description,
    /// The part, which decides the package.
    part: Option<String>,
    params: Params,
    skip_start_up: bool,
    /// DCO settings with a frequency of their own: RSELx, DCOCTL and the
    /// frequency.
    settings: Vec<(u8, u8, u64)>,
    /// The calibration constants in segment A, with what they give.
    calibrated: Vec<(Calibrated, u8, u8, u64)>,
    /// The ADC10's calibration in segment A.
    adc10: Option<Adc10Calibration>,
    /// The temperature that the ADC10's temperature sensor reads, in °C.
    temperature: Option<Measured<f64>>,
}

impl Config {
    /// The chip `device`, with its parameters, such as td(BOR), as the
    /// simulation chooses them. Building it fails until it is given its part.
    pub fn new(device: &'static Description) -> Config {
        Config {
            device,
            part: None,
            params: Params::default(),
            skip_start_up: false,
            settings: Vec::new(),
            calibrated: Vec::new(),
            adc10: None,
            temperature: None,
        }
    }

    /// The part, such as `MSP430G2553IN20`, whose package decides which of
    /// the ports' pads have pins. Building the chip fails if the
    /// description has no such part.
    pub fn part(mut self, part: &str) -> Config {
        self.part = Some(part.to_owned());
        self
    }

    /// The DCO's frequency with RSELx = `rsel` and DCOCTL = `dcoctl`, in Hz, in
    /// place of the one that the typical steps give. Building the chip fails if
    /// SLAS735J gives a range for the setting that `hz` is outside.
    pub fn dco_at(mut self, rsel: u8, dcoctl: u8, hz: u64) -> Config {
        self.settings.push((rsel, dcoctl, hz));
        self
    }

    /// The calibration constants CALBC1_xMHZ = `bcsctl1` and CALDCO_xMHZ =
    /// `dcoctl` in segment A, which make the DCO run at `hz`. Building the
    /// chip fails if `hz` is outside SLAS735J's tolerance of the
    /// calibration. A firmware image that has segment A puts its own
    /// constants there, which the DCO's frequencies do not follow.
    pub fn calibrated(mut self, at: Calibrated, bcsctl1: u8, dcoctl: u8, hz: u64) -> Config {
        self.calibrated.push((at, bcsctl1, dcoctl, hz));
        self
    }

    /// The ADC10's calibration in segment A, SLAS735J table 11. A firmware
    /// image that has segment A puts its own there.
    pub fn adc10_calibrated(mut self, calibration: Adc10Calibration) -> Config {
        self.adc10 = Some(calibration);
        self
    }

    /// The temperature that the ADC10's temperature sensor reads, in °C, its
    /// errors included. It is one value for the whole run, or a
    /// [`Quantity`](microsim_core::sim::Quantity) that changes. Without it,
    /// converting the sensor faults.
    pub fn temperature(mut self, celsius: impl Into<Measured<f64>>) -> Config {
        self.temperature = Some(celsius.into());
        self
    }

    /// Run the first instruction at power-on, without the wait of td(BOR), as
    /// hardware never does: for tests that count cycles from power-on, and for
    /// comparisons with simulators that start at once.
    pub fn skip_start_up(mut self) -> Config {
        self.skip_start_up = true;
        self
    }

    /// Set the parameter `symbol` of the chip's description, such as
    /// `"td(BOR)"`, to one of the datasheet's values or to a value of its
    /// own within the datasheet's limits. See [`microsim_core::param`].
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
        param_set(
            &device.name,
            &device.parameters,
            &pads(device),
            &mut self.params,
            symbol,
            value,
            force,
        )?;
        Ok(self)
    }
}

impl From<&'static Description> for Config {
    fn from(device: &'static Description) -> Config {
        Config::new(device)
    }
}

/// The MSP430 core as the core of a [`Machine`].
#[derive(Clone, Debug)]
pub struct Processor {
    pub cpu: Cpu,
    /// What the step in progress waits for the chip to do.
    waiting: Option<Waiting>,
    /// What the peripherals are still to hear of after the step, in order.
    tell: VecDeque<Request>,
    /// What the step comes to once they have.
    then: CoreStep,
    /// SR's low-power bits as the peripherals last heard of them.
    low_power: u16,
    /// The flash controller.
    flash: Option<PeripheralId>,
    /// What the flash controller kept the core from as the instruction in
    /// progress started, which its replay after an access sees again.
    busy: Option<flash::Busy>,
    /// The ADC10.
    adc10: Option<PeripheralId>,
    /// The ADC10's DTC writes that have halted the core.
    halted: u64,
    /// The low-power mode turned the DCO off, LPM3 or LPM4, and the core
    /// has not woken from it yet.
    dco_off: bool,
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
    fn new(flash: Option<PeripheralId>, adc10: Option<PeripheralId>) -> Processor {
        Processor {
            cpu: Cpu::new(),
            waiting: None,
            tell: VecDeque::new(),
            then: CoreStep::Running,
            low_power: 0,
            flash,
            busy: None,
            adc10,
            halted: 0,
            dco_off: false,
        }
    }

    /// The cycles of MCLK that the CPU takes to wake from LPM3 or LPM4 for
    /// an interrupt, if it does now: SLAS735J's tCPU,LPM3/4, "1/fMCLK +
    /// tClock,LPM3/4", where the DCO's wake-up time is tClock,LPM3/4, and
    /// which applies "only if DCOCLK is used for MCLK".
    fn wake(&mut self, chip: &Chip) -> Result<u64, ComponentFault> {
        if !(self.dco_off && self.cpu.sleeping() && self.cpu.next_interrupt().is_some()) {
            return Ok(0);
        }
        self.dco_off = false;
        let clocks = &chip.shared::<Shared>().clocks;
        if !clocks.mclk_dco {
            return Ok(0);
        }
        let Some(wake) = clocks.dco_wake else {
            return Err(ComponentFault::Unmodelled {
                what: "a wake-up from LPM3 or LPM4 with the DCO at a frequency for which \
                       SLAS735J figure 15 gives no wake-up time",
            });
        };
        let hz = u128::from(chip.clock().hz());
        let cycles = (u128::from(wake.as_ps()) * hz).div_ceil(1_000_000_000_000);
        Ok(u64::try_from(cycles).expect("a wake-up of microseconds") + 1)
    }

    /// The cycles for which the ADC10's DTC has halted the core since it
    /// last looked, one for each of its writes while the CPU was active.
    fn halts(&mut self, chip: &Chip) -> u64 {
        let Some(id) = self.adc10 else { return 0 };
        let halts = chip.io.peripherals.typed::<adc10::Adc10>(id).regs(adc10::Regs::halts);
        halts - std::mem::replace(&mut self.halted, halts)
    }

    /// What the flash controller keeps the core from, if the chip has one.
    fn busy(&self, chip: &Chip) -> Option<flash::Busy> {
        let id = self.flash?;
        Some(chip.io.peripherals.typed::<flash::Flash>(id).regs(flash::Regs::busy))
    }

    /// What a step of the core comes to for the chip. `before` is the
    /// registers before a step that did not wait: one that changed none of
    /// them jumped to itself and touched only memory, so its repetitions
    /// can be skipped, in whole repetitions, until an interrupt. A step
    /// that waited touched a peripheral or reported, so it never is.
    fn stepped(
        &mut self,
        step: Step,
        before: Option<Registers>,
        mem: &Memory,
    ) -> Result<CoreStep, ComponentFault> {
        let now = self.cpu.now();
        let then = match step {
            Step::Waiting { cycle, access } => return Ok(self.wait(cycle, access, mem)),
            Step::Illegal { pc, opcode } => {
                return Err(ComponentFault::InvalidOpcode { pc: u32::from(pc), opcode });
            }
            Step::FetchReset { .. } => return Ok(CoreStep::Waiting(now, Request::Reset(PUC))),
            Step::Disabled | Step::Asleep => CoreStep::Idle(1),
            Step::Ran(cycles) if before == Some(self.cpu.registers()) => {
                CoreStep::Idle(u64::from(cycles))
            }
            Step::Started(_) | Step::Ran(_) | Step::Entered { .. } => CoreStep::Running,
        };
        let low_power = match step {
            Step::Disabled => LOW_POWER,
            _ => self.cpu.registers().sr() & LOW_POWER,
        };
        if low_power != self.low_power {
            self.low_power = low_power;
            let dco_off = flag::CPUOFF | flag::SCG0 | flag::SCG1;
            self.dco_off = low_power & dco_off == dco_off;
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

/// The interrupt requests of the chip's lines, one bit a vector.
fn requests(lines: u64) -> Requests {
    Requests { maskable: lines & !(1 << NMI), nonmaskable: lines & 1 << NMI }
}

/// Put each peripheral of `device` that counts SMCLK or ACLK in a clock
/// domain of its own, which follows MCLK until it counts one: see
/// [`crate::bcs::Counting`]. So too Comparator_A+, which times its output
/// with a clock of its own: see [`crate::comp_a`]. The chip has a
/// peripheral for each of the description's, in its order.
fn place_counting(mut chip: Chip, device: &Description) -> Chip {
    for (index, peripheral) in device.peripherals.iter().enumerate() {
        if matches!(
            &peripheral.kind[..],
            "usci_a" | "usci_b" | "timer_a3" | "adc10" | "wdt_plus" | "comparator_a_plus"
        ) {
            let domain = chip.oscillator_add_following();
            chip.place(PeripheralId::from_index(index), domain);
        }
    }
    chip
}

/// Add the port, timer or Comparator_A+ `peripheral` of `device` to
/// `peripherals`, on `pins`, with the functions in `functions` and the
/// pulls `pulls`, against `rails` and with the parameters that `params`
/// choose.
fn push_wired(
    device: &Description,
    peripheral: &PeripheralDescription,
    ((pins, functions, pad_drivers), (rails, params)): (
        (&Pins, &Functions, &PadDrivers),
        (Rails, &Params),
    ),
    peripherals: &mut Peripherals,
    sim: &mut Builder,
) -> Result<PeripheralId, String> {
    let name = &peripheral.name;
    Ok(match &peripheral.kind[..] {
        "timer_a3" => {
            let new = new_timer(device, peripheral, (pins, functions), rails, sim)?;
            peripherals.push(name, new)
        }
        "comparator_a_plus" => {
            let new = new_comp_a(device, peripheral, (pins, functions), (rails, params), sim)?;
            peripherals.push(name, new)
        }
        _ => peripherals.push(
            name,
            port::new::<Shared>(device, peripheral, (pins, None), functions, pad_drivers, sim)?,
        ),
    })
}

/// Add the USCI `peripheral` of `device`, A or B, to `peripherals`, on
/// `pins` and with the functions in `functions`, on a supply on `rails`.
fn usci_push(
    device: &Description,
    peripheral: &PeripheralDescription,
    (pins, functions, rails): (&Pins, &Functions, Rails),
    peripherals: &mut Peripherals,
    sim: &mut Builder,
) -> Result<PeripheralId, String> {
    let name = &peripheral.name;
    let drivers = spi_drivers(name, functions, sim);
    match &peripheral.kind[..] {
        "usci_a" => {
            let txd = functions.outputs[&format!("{name}.TXD")];
            let driver = sim.driver_add(txd, INTERNAL);
            // SLAS735J, "USCI (UART Mode)": fUSCI is at most fSYSTEM.
            let limit = system_limit(device, rails)?;
            let new = usci_a::new(device, peripheral, pins, (txd, driver), (drivers, limit))?;
            Ok(peripherals.push(name, new))
        }
        _ => {
            let i2c = i2c_drivers(name, functions, sim);
            let new = usci_b::new(device, peripheral, pins, drivers, i2c)?;
            Ok(peripherals.push(name, new))
        }
    }
}

/// The reset logic of `device`, the component being built in `sim` on
/// `rails`, with RST/NMI on `rst`. It holds the chip in reset for td(BOR)
/// after power-on, as `params` choose it, unless the start-up is skipped,
/// and while VCC is below the brownout reset's levels.
fn reset_logic(
    device: &Description,
    (skip_start_up, params): (bool, &Params),
    (rst, rails): (Option<Pin>, Rails),
    sim: &mut Builder,
) -> Result<Async<reset::Logic>, String> {
    let Some(rst) = rst else { return Err("its package bonds no RST/NMI pin".to_owned()) };
    let component = sim.component();
    let delay = match skip_start_up {
        true => None,
        false => Some(reset::delay(device, params, sim, component)?),
    };
    let volts = |symbol| voltage(device, symbol, params, sim, component);
    let levels = reset::Levels {
        falling: volts("V(B_IT-)")?,
        hysteresis: volts("Vhys(B_IT-)")?,
        retention: volts("V(RAMh)")?,
    };
    let ram = device.memories.iter().find(|memory| memory.name == "ram");
    let Some(ram) = ram.map(|memory| memory.start) else { return Err("it has no RAM".to_owned()) };
    let supply = reset::Supply::new(sim, rails, levels, ram);
    Ok(reset::new(delay, supply, rst, reset::shortest_pulse(device, "t(reset)")?))
}

/// The nets of XIN and XOUT among `pins`, if the package has both, with the
/// chip's ground.
fn oscillator_pins(device: &Description, pins: &Pins, ground: NetId) -> Option<oscillator::Pins> {
    let net = |signal: &str| {
        let carries = |pad: &&Pad| {
            let is = |f: &Function| f.peripheral.as_deref() == Some("BCS") && f.signal == signal;
            pad.functions.iter().any(is)
        };
        pins.get(&device.pads.iter().find(carries)?.name).map(|pin| pin.net)
    };
    Some(oscillator::Pins { input: net("XIN")?, output: net("XOUT")?, ground })
}

/// The functions of the pins that models have: the outputs, each on a net
/// of its own that the port of the pin drives the pin from, the inputs, and
/// the pin oscillators, with their frequencies as `params` choose them.
fn functions(
    device: &Description,
    params: &Params,
    sim: &mut Builder,
) -> Result<Functions, String> {
    let pin_oscillator = pin_oscillator(device, params, sim)?;
    let mut functions = Functions { pin_oscillator, ..Functions::default() };
    for peripheral in device.peripherals.iter().filter(|p| p.kind == "timer_a3") {
        let name = &peripheral.name;
        for x in 0..timer_a::blocks(peripheral) {
            let output = format!("{name}.OUT{x}");
            functions.outputs.insert(output.clone(), sim.net_add(output));
            functions.inputs.insert(format!("{name}.CCI{x}A"));
            functions.inputs.insert(format!("{name}.CCI{x}B"));
        }
        functions.inputs.extend(["CLK", "INCLK"].map(|signal| format!("{name}.{signal}")));
    }
    for peripheral in device.peripherals.iter().filter(|&p| usci(p)) {
        let name = &peripheral.name;
        let mut outputs = vec!["SIMO", "SOMI", "CLK"];
        let mut inputs = vec!["SIMO", "SOMI", "CLK", "STE"];
        let own = if peripheral.kind == "usci_a" { ["TXD", "RXD"] } else { ["SCL", "SDA"] };
        outputs.extend(own.iter().filter(|&&signal| signal != "RXD"));
        inputs.extend(own.iter().filter(|&&signal| signal != "TXD"));
        for output in outputs.into_iter().map(|signal| format!("{name}.{signal}")) {
            functions.outputs.insert(output.clone(), sim.net_add(output));
        }
        functions.inputs.extend(inputs.into_iter().map(|signal| format!("{name}.{signal}")));
    }
    for peripheral in device.peripherals.iter().filter(|p| p.kind == "adc10") {
        for (_, y) in channels_of(device, &peripheral.name, "A") {
            let name = format!("{}.A{y}", peripheral.name);
            functions.analog.insert(name.clone(), sim.net_add(format!("{name}.AE")));
        }
    }
    for peripheral in device.peripherals.iter().filter(|p| p.kind == "comparator_a_plus") {
        let name = &peripheral.name;
        for (_, y) in channels_of(device, name, "CA") {
            let name = format!("{name}.CA{y}");
            functions.analog.insert(name.clone(), sim.net_add(format!("{name}.AE")));
        }
        let output = format!("{name}.CAOUT");
        functions.outputs.insert(output.clone(), sim.net_add(output));
    }
    Ok(functions)
}

/// The pin oscillators of `device`: each pad of a port whose group has
/// frequencies in the description, with its fit through them, as `params`
/// choose them. SLAS735J, "Pin-Oscillator Frequency – Ports Px", names the
/// groups P1.x, P2.x for P2.0 to P2.5, P2.6/7 and P3.x, and gives each at
/// loads of 10 pF and 20 pF, such as `foP1.x(CL=10pF)`. A group with only one
/// of them has no fit. None if the description has no group.
fn pin_oscillator(
    device: &Description,
    params: &Params,
    sim: &mut Builder,
) -> Result<Option<PinOscillator>, String> {
    let group = |pad: &str| {
        let (port, bit) = pad.strip_prefix('P')?.split_once('.')?;
        Some(match (port, bit) {
            ("2", "6" | "7") => "P2.6/7".to_owned(),
            _ => format!("P{port}.x"),
        })
    };
    let component = sim.component();
    let mut fits = BTreeMap::new();
    for pad in device.every_pad().filter(|pad| pad.port.is_some()) {
        let Some(group) = group(&pad.name) else { continue };
        let symbols =
            pin_osc::LOADS.map(|load| format!("fo{group}(CL={}pF)", load.as_af() / 1_000_000));
        let given = symbols.each_ref().map(|symbol| device.parameter(symbol).is_some());
        let fit = match given {
            [false, false] => continue,
            [true, true] => {
                let at = |symbol| frequency(device, symbol, params, sim, component);
                let [light, heavy] = [at(&symbols[0])?, at(&symbols[1])?];
                Some(pin_osc::Fit::new([light, heavy].map(Frequency::from_hz)))
            }
            _ => None,
        };
        fits.insert(pad.name.clone(), fit);
    }
    if fits.is_empty() {
        return Ok(None);
    }
    let net = sim.net_add("PINOSC".to_owned());
    Ok(Some(PinOscillator { net, fits }))
}

/// The pads that carry the channels of the peripheral `name` of `device`,
/// whose signals are `prefix` and y, such as the ADC10's Ay, with y.
fn channels_of(device: &Description, name: &str, prefix: &str) -> Vec<(String, u16)> {
    let mut channels = Vec::new();
    for pad in &device.pads {
        for function in pad.functions.iter().filter(|f| f.peripheral.as_deref() == Some(name)) {
            let y = function.signal.strip_prefix(prefix).and_then(|y| y.parse().ok());
            if let Some(y) = y.filter(|&y: &u16| y < 16) {
                channels.push((pad.name.clone(), y));
            }
        }
    }
    channels
}

/// The ADC10 `peripheral` of `device`, which reads the pins in `pins`
/// against `rails`, drives the analog enables in `functions` and takes SHI
/// from Timer0_A3's outputs there, with the parameters that `params`
/// choose and its temperature sensor at `temperature`.
fn new_adc10(
    device: &Description,
    peripheral: &PeripheralDescription,
    pins: &Pins,
    functions: &Functions,
    (rails, params, temperature): (Rails, &Params, Option<Measured<f64>>),
    sim: &mut Builder,
) -> Result<adc10::Adc10, String> {
    let name = &peripheral.name;
    let carries = |signal: &str| {
        let carries = |f: &Function| f.peripheral.as_deref() == Some(name) && f.signal == signal;
        let pad = device.pads.iter().find(|pad| pad.functions.iter().any(carries));
        pad.and_then(|pad| pins.get(&pad.name)).map(|pin| pin.net)
    };
    let mut channels = [None; 16];
    let mut enables = Vec::new();
    for (pad, y) in channels_of(device, name, "A") {
        channels[usize::from(y)] = pins.get(&pad).map(|pin| pin.net);
        let net = functions.analog[&format!("{name}.A{y}")];
        // ADC10AE0's bits are A0 to A7, and ADC10AE1's 4 to 7 are A12 to
        // A15, so that bit y of both is Ay. SLAU144K tables 22-6 and 22-7.
        enables.push((y, sim.driver_add(net, INTERNAL)));
    }
    let timer =
        device.peripherals.iter().find(|p| p.kind == "timer_a3" && p.n.as_deref() == Some("0"));
    let trigger =
        |x| timer.and_then(|t| functions.outputs.get(&format!("{}.OUT{x}", t.name)).copied());
    let (veref_plus, vref_minus) = (carries("VEREF+"), carries("VREF-"));
    let triggers = [trigger(1), trigger(0), trigger(2)];
    let ram = device.memories.iter().find(|memory| memory.name == "ram");
    let ram = ram.and_then(|ram| Some(ram.start..ram.start + ram.size?));
    let ram = ram.ok_or("its RAM has no size")?;
    let flash = device.memories.iter().filter(|memory| memory.name != "ram");
    let flash = flash.map(|memory| Some(memory.start..memory.start + memory.size?));
    let flash = flash.collect::<Option<_>>().ok_or("a memory of it has no size")?;
    let vref_output = carries("VREF+").and_then(|net| {
        let channel = channels.iter().position(|&channel| channel == Some(net))?;
        let driver = sim.driver_add(net, adc10::VREF_OUTPUT);
        sim.push_pull(driver, "VREF+");
        Some((driver, channel as u16))
    });
    let wiring = adc10::Wiring {
        channels,
        veref_plus,
        vref_minus,
        vref_output,
        rails,
        triggers,
        ram,
        flash,
    };
    let component = sim.component();
    let osc_hz = frequency(device, "fADC10OSC", params, sim, component)?;
    let volts = |symbol| voltage(device, symbol, params, sim, component);
    let vref = [volts("VREF+(1.5V)")?, volts("VREF+(2.5V)")?];
    let refon = [time(device, "tREFON", params, sim, component)?, longest(device, "tREFON")?];
    let (vmid_sample, sensor_sample) =
        (least(device, "tVMID(sample)")?, least(device, "tSensor(sample)")?);
    let params = adc10::Params { osc_hz, vref, temperature, refon, vmid_sample, sensor_sample };
    adc10::new(peripheral, wiring, params, enables)
}

/// The Comparator_A+ `peripheral` of `device`, which reads the pins in
/// `pins` against `rails`, drives the analog enables and CAOUT in
/// `functions`, with the parameters that `params` choose.
fn new_comp_a(
    device: &Description,
    peripheral: &PeripheralDescription,
    (pins, functions): (&Pins, &Functions),
    (rails, params): (Rails, &Params),
    sim: &mut Builder,
) -> Result<comp_a::CompA, String> {
    let name = &peripheral.name;
    let (mut nets, mut enables) = ([None; 8], [None; 8]);
    for (pad, y) in channels_of(device, name, "CA").into_iter().filter(|&(_, y)| y < 8) {
        let y = usize::from(y);
        nets[y] = pins.get(&pad).map(|pin| pin.net);
        let net = functions.analog[&format!("{name}.CA{y}")];
        enables[y] = Some(sim.driver_add(net, INTERNAL));
    }
    let out = sim.driver_add(functions.outputs[&format!("{name}.CAOUT")], INTERNAL);
    let mut crossing =
        || sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, 1.0, Time::ZERO);
    let (crossing, supply) = (crossing(), [crossing(), crossing()]);
    let wiring = comp_a::Wiring { pins: nets, enables, out, crossing, supply, rails };
    let component = sim.component();
    let volts = |symbol| voltage(device, symbol, params, sim, component);
    let tap = |symbol| ratio(device, symbol, params, sim, component).map(Ratio::as_fraction);
    let reference = [tap("V(Ref025)")?, tap("V(Ref050)")?];
    let offset = volts("V(offset)")?;
    let time = |symbol| time(device, symbol, params, sim, component);
    let response = [time("t(response)(CAF=0)")?, time("t(response)(CAF=1)")?];
    comp_a::new(peripheral, wiring, comp_a::Params { reference, offset, response })
}

/// The DCO, which runs at `hz` after reset, with the frequencies of
/// `settings` and `calibrated`.
fn dco_of(
    hz: u64,
    settings: &[(u8, u8, u64)],
    calibrated: &[(Calibrated, u8, u8, u64)],
) -> Result<Dco, String> {
    let mut dco = Dco::new(hz)?;
    for &(rsel, dcoctl, hz) in settings {
        dco.give(rsel, dcoctl, hz)?;
    }
    for &(at, calbc1, caldco, hz) in calibrated {
        at.check(calbc1, hz)?;
        dco.give(calbc1 & bcsctl1::RSEL, caldco, hz)?;
    }
    Ok(dco)
}

/// Whether `peripheral` is USCI_A0 or USCI_B0, whose flags are in IE2 and
/// IFG2 and which have models.
fn usci(peripheral: &PeripheralDescription) -> bool {
    matches!(&peripheral.kind[..], "usci_a" | "usci_b") && peripheral.n.as_deref() == Some("0")
}

/// The drivers of the SPI outputs of the USCI `name`, on their nets in
/// `functions`.
fn spi_drivers(name: &str, functions: &Functions, sim: &mut Builder) -> spi::Drivers {
    let net = |signal| functions.outputs[&format!("{name}.{signal}")];
    let [clk, simo, somi] =
        ["CLK", "SIMO", "SOMI"].map(|signal| sim.driver_add(net(signal), INTERNAL));
    spi::Drivers { clk, simo, somi }
}

/// The drivers of the I2C outputs of the USCI `name`, on their nets in
/// `functions`.
fn i2c_drivers(name: &str, functions: &Functions, sim: &mut Builder) -> i2c::Drivers {
    let net = |signal| functions.outputs[&format!("{name}.{signal}")];
    let [scl, sda] = ["SCL", "SDA"].map(|signal| sim.driver_add(net(signal), INTERNAL));
    i2c::Drivers { scl, sda }
}

/// Gives the flash controller `id` the memories of `device` other than
/// RAM in `map`, as the core's writes to them go to it.
fn memories_claim(device: &Description, map: &mut AddressMap, id: PeripheralId) {
    for memory in device.memories.iter().filter(|memory| memory.name != "ram") {
        let size = memory.size.unwrap_or(0);
        map.claim(memory.start, memory.start + size - 1, id);
    }
}

/// Writes segment A of `memory` with the DCO's `calibrated` settings and
/// the ADC10's calibration `adc10`, see [`tlv::segment_a`].
fn segment_a_write(
    memory: &mut Memory,
    calibrated: &[(Calibrated, u8, u8, u64)],
    adc10: Option<Adc10Calibration>,
) -> Result<(), String> {
    let dco = calibrated.iter().map(|&(at, bcsctl1, dcoctl, _)| (at, bcsctl1, dcoctl));
    let segment_a = tlv::segment_a(&dco.collect::<Vec<_>>(), adc10);
    for (addr, byte) in (tlv::SEGMENT_A..).zip(segment_a) {
        let Some(byte) = byte else { continue };
        if memory.debug_write(addr, Size::Byte, byte.into()).is_none() {
            return Err("it has no segment A for the calibration data".to_owned());
        }
    }
    Ok(())
}

/// The timer `peripheral` of `device`, which drives its outputs' nets in
/// `functions` and reads the pins in `pins`. Timer0_A3's CCI0B is ACLK, its
/// CCI1B Comparator_A+'s CAOUT, and its INCLK and CCI2B the pin oscillators,
/// read against `rails` by the ports' thresholds. SLAS735J table 12.
fn new_timer(
    device: &Description,
    peripheral: &PeripheralDescription,
    (pins, functions): (&Pins, &Functions),
    rails: Rails,
    sim: &mut Builder,
) -> Result<timer_a::Timer<Shared>, String> {
    let name = &peripheral.name;
    let outputs: Vec<_> = (0..timer_a::blocks(peripheral))
        .map(|x| sim.driver_add(functions.outputs[&format!("{name}.OUT{x}")], INTERNAL))
        .collect();
    let mut internal = BTreeMap::new();
    let mut read = |net| {
        let thresholds = device.thresholds.iter().map(Thresholds::by_supply).collect();
        let now = sim.now();
        let input = sim.nets_mut().input_add(net, rails, thresholds, now);
        timer_a::Signal::Output(Pin { net, input })
    };
    let comparator = device.peripherals.iter().find(|p| p.kind == "comparator_a_plus");
    let caout = comparator.and_then(|c| functions.outputs.get(&format!("{}.CAOUT", c.name)));
    let first = peripheral.n.as_deref() == Some("0");
    if let Some(&net) = caout.filter(|_| first) {
        internal.insert("CCI1B".to_owned(), read(net));
    }
    if let Some(oscillator) = functions.pin_oscillator.as_ref().filter(|_| first) {
        let signal = read(oscillator.net);
        internal.extend([("INCLK".to_owned(), signal), ("CCI2B".to_owned(), signal)]);
    }
    if first {
        internal.insert("CCI0B".to_owned(), timer_a::Signal::Aclk);
    }
    // SLAS735J, "Timer_A": fTA is at most fSYSTEM.
    let limit = system_limit(device, rails)?;
    timer_a::new::<Shared>(device, peripheral, (pins, &internal), (outputs, limit))
}

/// fSYSTEM, the fastest clock that a peripheral of `device` may count at a
/// pin, which DVCC's speed grade gives at the voltage on `rails`.
fn system_limit(device: &Description, rails: Rails) -> Result<Limit, String> {
    let dvcc = device.supplies.iter().find(|supply| supply.name == "DVCC");
    let Some(speed) = dvcc.and_then(|supply| supply.speed.clone()) else {
        return Err("its description gives DVCC no speed grade".to_owned());
    };
    Ok(Limit::Supply { speed, rails })
}

/// What a memory is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Ram,
    Info,
    Flash,
}

/// A memory the core reaches at once.
#[derive(Clone, Debug)]
struct Region {
    kind: Kind,
    start: u32,
    bytes: Vec<u8>,
    /// Which bytes hold a known value: in RAM, those written since
    /// power-on, and in the information memory, those loaded.
    known: Vec<bool>,
}

/// The memories of a chip.
#[derive(Clone, Debug)]
pub struct Memory {
    regions: Vec<Region>,
}

impl Memory {
    /// The memories of `device`: RAM that nothing has written, flash
    /// erased, and the information memory as shipped.
    fn new(device: &Description) -> Result<Memory, String> {
        let mut regions = Vec::new();
        for memory in &device.memories {
            let kind = match &memory.name[..] {
                "ram" => Kind::Ram,
                "info" => Kind::Info,
                "flash" => Kind::Flash,
                name => return Err(format!("its memory {name} has no model")),
            };
            let Some(size) = memory.size else {
                return Err(format!("its memory {} has no size", memory.name));
            };
            let size = size as usize;
            let erased = if kind == Kind::Ram { 0x00 } else { 0xFF };
            let known = vec![kind == Kind::Flash; size];
            regions.push(Region { kind, start: memory.start, bytes: vec![erased; size], known });
        }
        Ok(Memory { regions })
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

    /// A byte of RAM, flash or the information memory without side
    /// effects, for tests and debuggers. `None` where there is none, or
    /// where it holds no known value.
    pub fn peek(&self, addr: u32) -> Option<u8> {
        let (region, offset) = self.find(addr)?;
        region.known[offset].then(|| region.bytes[offset])
    }

    /// Whether `addr` is in RAM.
    fn is_ram(&self, addr: u32) -> bool {
        self.find(addr).is_some_and(|(region, _)| region.kind == Kind::Ram)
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
}

impl CoreMemory for Memory {
    /// Put the segments into flash or the information memory. A segment
    /// that falls on anything else, or on more than one memory, does not
    /// fit.
    fn load(&mut self, segments: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        for segment in segments {
            let out = LoadError::OutOfRange { addr: segment.addr, len: segment.data.len() };
            let Some((region, offset)) = self.find_mut(segment.addr) else { return Err(out) };
            let span = offset..offset + segment.data.len();
            if region.kind == Kind::Ram || span.end > region.bytes.len() {
                return Err(out);
            }
            region.bytes[span.clone()].copy_from_slice(&segment.data);
            region.known[span].fill(true);
        }
        Ok(())
    }

    /// The RAM loses what it holds while VCC is below V(RAMh). Nothing else
    /// asks anything of the memories.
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

    /// Nothing has written the RAM.
    fn power_off(&mut self) {
        for region in &mut self.regions {
            if region.kind == Kind::Ram {
                region.bytes.fill(0);
                region.known.fill(false);
            }
        }
    }

    /// The MSP430 is little-endian: the byte at `addr` is the least
    /// significant. SLAU144K section 1.4.5. Memory that holds no known
    /// value is left to [`CoreMemory::unclaimed`].
    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        self.value(self.span(addr, size)?)
    }

    /// A debugger writes flash and the information memory too, as a
    /// programmer does.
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

    /// The flash controller reads flash and the information memory, which
    /// it programs.
    fn master_read(&mut self, addr: u32, size: Size) -> Option<Result<u32, ComponentFault>> {
        let span = self.span(addr, size)?;
        if self.is_ram(addr) {
            return Some(Err(ComponentFault::Unmodelled { what: "a bus master's access to RAM" }));
        }
        Some(self.value(span).ok_or(ComponentFault::Undefined {
            what: "a write to information memory that nothing has written, which holds what \
                   the chip was shipped with",
        }))
    }

    /// The flash controller writes flash and the information memory, as it
    /// programs and erases them, and the ADC10's DTC writes RAM, the only
    /// memory it is let write.
    fn master_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.span(addr, size)?;
        self.debug_write(addr, size, value)
    }

    /// An access to memory reaches here only where it holds no known
    /// value.
    fn unclaimed(&mut self, access: IoAccess) -> Result<u32, ComponentFault> {
        match self.find(access.addr()) {
            Some((Region { kind: Kind::Ram, .. }, _)) => Err(UNWRITTEN_READ),
            Some(_) => Err(UNKNOWN_INFO),
            None => Err(ComponentFault::BadDataAddress { addr: access.addr() }),
        }
    }
}

/// The core's bus on the chip: memory answers at once, and the rest is
/// left to the chip. A write to flash or the information memory is the
/// flash controller's.
struct ChipBus<'a> {
    mem: &'a mut Memory,
    /// What the flash controller keeps the core from, if the chip has one.
    busy: Option<flash::Busy>,
}

impl ChipBus<'_> {
    /// Whether the flash controller's BUSY is set.
    fn busy(&self) -> bool {
        self.busy.is_some_and(|busy| busy.busy)
    }
}

impl Bus for ChipBus<'_> {
    fn fetch(&mut self, addr: u32) -> Result<Option<u16>, ComponentFault> {
        let Some((region, _)) = self.mem.find(addr) else { return Ok(None) };
        if region.kind != Kind::Ram && self.busy() {
            return match self.busy.is_some_and(|busy| busy.block) {
                true => Err(BLOCK_FETCH),
                false => Ok(Some(JMP_SELF)),
            };
        }
        match self.mem.value(addr..addr + 2) {
            Some(word) => Ok(Some(word as u16)),
            None if region.kind == Kind::Ram => Err(UNWRITTEN_FETCH),
            None => Err(UNKNOWN_INFO),
        }
    }

    /// A read of RAM that nothing has written is left to the chip too, as
    /// [`Processor::wait`] reports it.
    fn read(&mut self, addr: u32, width: Width) -> Result<Answer<u16>, ComponentFault> {
        let Some((region, _)) = self.mem.find(addr) else { return Ok(Answer::Io) };
        if region.kind != Kind::Ram && self.busy() {
            return Err(BUSY_READ);
        }
        let bytes = match width {
            Width::Byte => 1,
            Width::Word => 2,
        };
        match self.mem.value(addr..addr + bytes) {
            Some(value) => Ok(Answer::Now(value as u16)),
            None if region.kind == Kind::Ram => Ok(Answer::Io),
            None => Err(UNKNOWN_INFO),
        }
    }

    fn write(&mut self, addr: u32, width: Width, value: u16) -> Result<Answer<()>, ComponentFault> {
        let Some((region, offset)) = self.mem.find_mut(addr) else { return Ok(Answer::Io) };
        if region.kind != Kind::Ram && self.busy.is_some() {
            return Ok(Answer::Io);
        }
        if region.kind != Kind::Ram {
            return Err(ComponentFault::Unmodelled {
                what: "a write to flash or information memory, which the flash controller \
                       programs",
            });
        }
        let bytes = match width {
            Width::Byte => 1,
            Width::Word => 2,
        };
        for (n, byte) in value.to_le_bytes().into_iter().take(bytes).enumerate() {
            region.bytes[offset + n] = byte;
            region.known[offset + n] = true;
        }
        Ok(Answer::Now(()))
    }
}

/// The parameter `symbol` of `device`, in Hz, as `params` choose it for the
/// component `component` of `sim`. The description has to have it checked,
/// and a frequency.
fn frequency(
    device: &Description,
    symbol: &str,
    params: &Params,
    sim: &Sim,
    component: ComponentId,
) -> Result<u64, String> {
    let parameter = device.parameter(symbol).filter(|parameter| parameter.checked);
    let Some(parameter) = parameter.filter(|parameter| parameter.frequency().is_some()) else {
        return Err(format!("its description needs a checked parameter {symbol}, a frequency"));
    };
    Ok(parameter.frequency_in(params, sim, component)?.as_hz())
}

/// The voltage `symbol` of `device` in volts, as `params` choose it for
/// `component` in `sim`: its description's checked parameter of that name.
fn voltage(
    device: &Description,
    symbol: &str,
    params: &Params,
    sim: &Sim,
    component: ComponentId,
) -> Result<f64, String> {
    let parameter = device.parameter(symbol).filter(|parameter| parameter.checked);
    let Some(parameter) = parameter.filter(|parameter| parameter.voltage().is_some()) else {
        return Err(format!("its description needs a checked parameter {symbol}, a voltage"));
    };
    Ok(parameter.voltage_in(params, sim, component)?.as_volts())
}

/// The ratio `symbol` of `device`, as `params` choose it for `component` in
/// `sim`: its description's checked parameter of that name.
fn ratio(
    device: &Description,
    symbol: &str,
    params: &Params,
    sim: &Sim,
    component: ComponentId,
) -> Result<Ratio, String> {
    let parameter = device.parameter(symbol).filter(|parameter| parameter.checked);
    let Some(parameter) = parameter.filter(|parameter| parameter.ratio().is_some()) else {
        return Err(format!("its description needs a checked parameter {symbol}, a ratio"));
    };
    parameter.ratio_in(params, sim, component)
}

/// The time `symbol` of `device`, as `params` choose it for `component` in
/// `sim`: its description's checked parameter of that name.
fn time(
    device: &Description,
    symbol: &str,
    params: &Params,
    sim: &Sim,
    component: ComponentId,
) -> Result<Time, String> {
    let parameter = device.parameter(symbol).filter(|parameter| parameter.checked);
    let Some(parameter) = parameter.filter(|parameter| parameter.time().is_some()) else {
        return Err(format!("its description needs a checked parameter {symbol}, a time"));
    };
    parameter.time_in(params, sim, component)
}

/// The maximum of `device`'s checked parameter `symbol`, a time: what firmware
/// has to wait for on any chip.
fn longest(device: &Description, symbol: &str) -> Result<Time, String> {
    let limits = time_limits(device, symbol)?;
    limits.maximum.ok_or_else(|| format!("its parameter {symbol} needs a maximum"))
}

/// The minimum of `device`'s checked parameter `symbol`, a time: what firmware
/// has to keep to on any chip.
fn least(device: &Description, symbol: &str) -> Result<Time, String> {
    let limits = time_limits(device, symbol)?;
    limits.minimum.ok_or_else(|| format!("its parameter {symbol} needs a minimum"))
}

fn time_limits(device: &Description, symbol: &str) -> Result<Limits<Time>, String> {
    let parameter = device.parameter(symbol).filter(|parameter| parameter.checked);
    let limits = parameter.and_then(microsim_desc::Parameter::time);
    limits.ok_or_else(|| format!("its description needs a checked parameter {symbol}, a time"))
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

    /// CPUOFF stops MCLK, and SCG1 stops SMCLK, which may run from the same
    /// oscillator. LPM2 to LPM4 have both set. SLAU144K table 2-2.
    fn stops_clock(mode: u32) -> bool {
        let both = mode::CPUOFF | mode::SCG1;
        mode & both == both
    }

    /// The chip adds a net to `sim` for each pin of a port, and for RST/NMI,
    /// that `wiring` does not put on a net of the board, named like `P1.3` or
    /// `RST`. RST/NMI has no pull-up of its own, so the board needs one.
    fn build(sim: &mut Builder, config: Config, wiring: Wiring) -> Result<Mcu, BuildError> {
        let Config {
            device,
            part,
            params,
            skip_start_up,
            settings,
            calibrated,
            adc10,
            temperature,
        } = config;
        let (part, package) = package(device, part.as_deref())
            .map_err(|why| BuildError::Config { chip: device.name.clone(), why })?;
        let refuse = |why: String| BuildError::Config { chip: part.to_owned(), why };
        let rails =
            wiring.rails.ok_or_else(|| refuse("it is built without its rails".to_owned()))?;
        let pins = pin_nets(device, (part, package, true), &wiring.pads, rails, sim)
            .map_err(BuildError::NoSuchPad)?;
        let oscillator = oscillator_pins(device, &pins, rails.gnd);
        let rst = rst_pin(device, &pins);
        // fDCO(7,3) is the DCO's frequency after a PUC: BCSCTL1 resets to 87h
        // and DCOCTL to 60h, SLAU144K table 5-1, which are RSELx = 7, DCOx = 3
        // and MODx = 0.
        let chosen =
            |symbol| frequency(device, symbol, &params, sim, sim.component()).map_err(refuse);
        let (hz, vlo) = (chosen("fDCO(7,3)")?, chosen("fVLO")?);
        let lf_duty =
            ratio(device, "DC(LFXT1,LF)", &params, sim, sim.component()).map_err(refuse)?;
        let dco = dco_of(hz, &settings, &calibrated).map_err(refuse)?;

        let pad_drivers = pad_drivers(device, &params, sim).map_err(refuse)?;
        let functions = functions(device, &params, sim).map_err(refuse)?;
        let (mut peripherals, mut map) = (Peripherals::new(), AddressMap::new());
        let (mut shared, mut flash_id, mut adc10_id) = (None, None, None);
        for peripheral in &device.peripherals {
            let name = &peripheral.name;
            let id = match &peripheral.kind[..] {
                "sfr" => {
                    let clocks = Clocks::new(hz);
                    shared =
                        Some(Shared::new(peripheral, clocks, oscillator, rst).map_err(refuse)?);
                    peripherals.push(name, Sfr::new(device, MODELLED).map_err(refuse)?)
                }
                "bcs_plus" => {
                    let bcs = Bcs::new(peripheral, dco.clone(), (vlo, lf_duty)).map_err(refuse)?;
                    peripherals.push(name, bcs)
                }
                "wdt_plus" => peripherals.push(name, wdt::new(peripheral.base.unwrap_or(0))),
                "flash" => {
                    let new = flash::new(device, peripheral).map_err(refuse)?;
                    let id = peripherals.push(name, new);
                    memories_claim(device, &mut map, id);
                    *flash_id.insert(id)
                }
                "port" | "port_no_interrupt" | "timer_a3" | "comparator_a_plus" => {
                    let wired = ((&pins, &functions, &pad_drivers), (rails, &params));
                    push_wired(device, peripheral, wired, &mut peripherals, sim).map_err(refuse)?
                }
                "usci_a" | "usci_b" if usci(peripheral) => {
                    let wired = (&pins, &functions, rails);
                    usci_push(device, peripheral, wired, &mut peripherals, sim).map_err(refuse)?
                }
                "adc10" => {
                    let analog = (rails, &params, temperature.clone());
                    let new = new_adc10(device, peripheral, &pins, &functions, analog, sim);
                    *adc10_id.insert(peripherals.push(name, new.map_err(refuse)?))
                }
                _ => peripherals.push(name, Unmodelled::new(peripheral)),
            };
            for register in &peripheral.registers {
                map.claim(register.address, register.address + register.size / 8 - 1, id);
            }
        }
        let logic =
            reset_logic(device, (skip_start_up, &params), (rst, rails), sim).map_err(refuse)?;
        peripherals.push("RESET", logic);
        let Some(shared) = shared else {
            return Err(refuse("it has no SFRs".to_owned()));
        };

        let chip = Chip::new(Io::new(peripherals, map), hz).with_shared(SharedState::new(shared));
        let chip = place_counting(chip, device);
        let mut memory = Memory::new(device).map_err(refuse)?;
        segment_a_write(&mut memory, &calibrated, adc10).map_err(refuse)?;
        let processor = Processor::new(flash_id, adc10_id);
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
        self.dco_off = false;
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
        // The DTC's writes since the last instruction began each halted the
        // core for a cycle of MCLK, SLAU144K section 22.2.7. The core takes
        // them before the next.
        let halts = self.halts(chip);
        if halts > 0 {
            self.cpu.skip_until(self.cpu.now() + halts);
            return Ok(CoreStep::Running);
        }
        self.cpu.requests_set(requests(lines));
        let wake = self.wake(chip)?;
        if wake > 0 {
            self.cpu.skip_until(self.cpu.now() + wake);
            return Ok(CoreStep::Running);
        }
        let busy = self.busy(chip);
        self.busy = busy;
        // SLAU144K section 7.3.4: "Interrupts are automatically disabled
        // during any flash operation" on the MSP430G2xx.
        let lines = if busy.is_some_and(|busy| busy.busy) { 0 } else { lines };
        self.cpu.requests_set(requests(lines));
        let before = self.cpu.registers();
        let step = self.cpu.step(&mut ChipBus { mem, busy })?;
        self.stepped(step, Some(before), mem)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        _: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        let busy = self.busy;
        let answer = match self.waiting.take().expect("the core waits for the chip") {
            Waiting::Told => return answer.map(|_| self.next()),
            Waiting::Cpu => answer.map(|value| value as u16),
            Waiting::Unwritten(addr, width) => answer.map(|_| {
                let bytes = match width {
                    Width::Byte => 1,
                    Width::Word => 2,
                };
                let at = |addr| mem.find(addr).map_or(0, |(region, offset)| region.bytes[offset]);
                (0..bytes).fold(0, |value, n| value | u16::from(at(addr + n)) << (8 * n))
            }),
        };
        let step = self.cpu.resume(&mut ChipBus { mem, busy }, answer)?;
        self.stepped(step, None, mem)
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        let lines = lines.low();
        self.cpu.requests_set(requests(lines));
        self.cpu.next_interrupt().is_some()
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cpu.skip_until(cycle);
    }
}

#[cfg(test)]
pub(crate) mod tests;
