//! An STM8 chip: the core, its memories and its peripherals, built from a
//! [`Description`].
//!
//! # Memories
//!
//! RAM, flash, the data EEPROM and the option bytes are memories the core
//! reaches at once. SRAM holds no known value at power-on, so a read of a
//! byte of RAM that nothing has written is a finding, and so is a fetch of
//! one a fault. Erased flash and EEPROM read as 0x00, as erasing writes
//! 0x00, RM0016 rev 14, sections 4.6.2 and 4.6.4. The option bytes are as
//! the chip is shipped, and an access to a reserved byte among them faults.
//! A firmware image goes into flash, the EEPROM and the option bytes, as a
//! programmer puts it. The core's writes to them go to the FLASH
//! peripheral, which programs them. A read of a
//! memory that cannot be read while the FLASH programs faults, and so does
//! loading a block other than from RAM. So does any access to a memory
//! whose contents are not modelled, such as the unique ID.
//!
//! # Peripherals
//!
//! Each peripheral of the description is on the bus at its registers. Those
//! of a kind with a model work, and touching any other faults, naming the
//! register. The interrupt controller's priorities and CFG_GCR's AL bit are
//! peripherals' registers that the core takes before each step, as the
//! chip's interrupt requests are. The peripherals request IRQ n on line n,
//! and hear when the core enters its handler, as EXTI clears a latched edge
//! then. The core refuses to write EXTI_CR1 or EXTI_CR2 below interrupt
//! level 3, which RM0016 forbids, as the registers cannot tell.
//!
//! # Pins
//!
//! Each pad of a port that the package bonds to a pin has a net, named like
//! `PD5`, which the port drives. NRST has a net of its
//! own, named `NRST`, which the reset logic drives.
//! Other pins of no port have none. A peripheral's output that the model
//! drives, such as UART1's TX, has a net of its own, named like `UART1.TX`,
//! which the port of its pin passes on. A peripheral's input reads its pin.
//! Which pin carries a function, the AFR bits of OPT2 decide.
//!
//! # Clock and reset
//!
//! The chip starts at 2 MHz: the HSI RC oscillator of 16 MHz, divided by 8.
//! RM0016 rev 14, section 9.1.2, and DS6120 rev 15 and DS7147 rev 10, table
//! 34. The clock controller changes the divider, and switches to the HSE
//! crystal, if the board has one. The
//! chip stays in reset for tTEMP after power-on, and while NRST is low.
//!
//! fMASTER is a clock domain under the chip's clock, which HALT stops, and
//! each peripheral clock gate is one under fMASTER's.
//! Most peripherals are on fMASTER or behind their gate. The ports, EXTI,
//! the ITC, CLK, the AWU, the IWDG, the beeper and the reset logic are on
//! the chip's clock, which goes on through Halt and Active-halt mode.
//!
//! An illegal opcode resets the chip, RM0016 rev 14, section 8.3.5: the core
//! asks the chip for a reset, which RST takes. Without
//! RST, the request faults. HALT stops the clocks until an interrupt that
//! wakes the chip, in Halt mode, or in Active-halt mode with AWU_CSR.AWUEN
//! set. WFI with AWUEN set faults, as RM0016 rev 14
//! section 12.4.1 has the AWU wake the chip from Wait mode too, which is
//! not modelled.

use std::collections::BTreeMap;
use std::ops::Range;

use halt::{Halted, Mode};
use microsim_core::chip::{
    BuildError, Chip, Core, DomainId, Io, IoAccess, Machine, Memory as CoreMemory, NoSuchPad,
    Request, SharedState, Step as CoreStep, Supply, SupplyPin, Wiring, oscillator,
};
use microsim_core::finding::FindingKind;
use microsim_core::param::{Param, Parameter, Params};
use microsim_core::part::{Item, SetupError};
use microsim_core::peripheral::{AddressMap, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{Electrical, Electricals, InputId, NetId, Rails};
use microsim_core::sim::{Builder, Sim, Time};
use microsim_core::{ComponentFault, ComponentId, Lines};
use microsim_desc::{PadDrivers, param_set};
use microsim_loader::{LoadError, Segment};

use crate::cfg::Cfg;
use crate::clk::Clk;
use crate::description::{
    Description, MemoryKind, OptionBit, PadDescription, PeripheralDescription, VECTORS,
};
use crate::flag::{I0, I1};
use crate::gate::ClockDomains;
use crate::hsi::Hsi;
use crate::itc::Itc;
use crate::lsi::Lsi;
use crate::remap::{Pin, Remap, Route};
use crate::rst::Rst;
use crate::shared::Shared;
use crate::unmodelled::Unmodelled;
use crate::{
    Access, Answer, Bus, Cpu, Registers, Requests, Sleep, Step, adc, awu, beep, clk, exti, flash,
    gpio, halt, i2c, iwdg, reset, spi, tim2, tim4, uart, wwdg,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The nominal frequency of the core and the peripherals after reset: HSI/8.
/// RM0016 rev 14, section 9.1.2, and DS6120 rev 15, table 34.
pub const RESET_HZ: u64 = 2_000_000;

/// What the core reports itself as, in findings.
const BY: &str = "the STM8 core";

/// An STM8 chip in a simulation.
pub type Mcu = Machine<Processor>;

/// An STM8 chip in a simulation of its own.
pub type Standalone = microsim_core::chip::Standalone<Processor>;

/// What an STM8 chip is built from: the part, as its description gives
/// it, and the values of its parameters.
#[derive(Clone, Debug)]
pub struct Config {
    pub device: &'static Description,
    params: Params,
    skip_start_up: bool,
    unique_id: Option<Vec<u8>>,
}

impl Config {
    /// The part `device`, with its parameters as the simulation chooses
    /// them.
    pub fn new(device: &'static Description) -> Config {
        let params = Params::default();
        Config { device, params, skip_start_up: false, unique_id: None }
    }

    /// Run the first instruction at power-on, without the wait of tTEMP,
    /// as hardware never does: for tests that count cycles from power-on,
    /// and for comparisons with simulators that start at once.
    pub fn skip_start_up(mut self) -> Config {
        self.skip_start_up = true;
        self
    }

    /// Set the chip's unique ID to `id`, its bytes in the order of their
    /// addresses, the least significant first: the X and Y co-ordinates on
    /// the wafer in two bytes each, the wafer's number and the lot's in
    /// seven (DS6120 rev 15 table 15, DS5855 rev 16 and DS5839 rev 13 table
    /// 14).
    ///
    /// Without it the chip has [`UNIQUE_ID`], the same in every run and in
    /// every chip. Refused if the part has no unique ID, as the STM8S003
    /// has none, or if `id` is not of its length.
    pub fn unique_id(mut self, id: &[u8]) -> Result<Config, SetupError> {
        let name = &self.device.name;
        let memories = &self.device.memories;
        let Some(memory) = memories.iter().find(|memory| memory.kind == MemoryKind::UniqueId)
        else {
            let why = format!("the {name} has no unique ID");
            return Err(SetupError::unsupported(Item::UniqueId, why));
        };
        let (bytes, given) = (memory.size as usize, id.len());
        if given != bytes {
            let part = Some(name.clone());
            return Err(SetupError::Bytes { part, item: Item::UniqueId, bytes, given });
        }
        self.unique_id = Some(id.to_vec());
        Ok(self)
    }

    /// Set the parameter `symbol` of the chip's description, such as
    /// `"tTEMP"`, to one of the datasheet's values or to a value of its own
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
        let pads: Vec<_> = device.pads.iter().map(|pad| pad.name.clone()).collect();
        param_set(&device.chip, &device.parameters, &pads, &mut self.params, symbol, value, force)?;
        Ok(self)
    }
}

/// What the pads of `component`, a `device` with `params`, pull and drive
/// through, and what the driver of NRST is like, whose pull-up is a parameter
/// of its own.
///
/// The STM8S has no pull-downs.
fn pad_drivers(
    device: &Description,
    params: &Params,
    sim: &Sim,
    component: ComponentId,
) -> Result<(PadDrivers, Electricals), String> {
    let Description { pads, parameters, outputs, .. } = device;
    let pads = pads.iter().map(|pad| pad.name.clone());
    let pads: Vec<_> = pads.chain(["NRST".to_owned()]).collect();
    let pad_drivers =
        PadDrivers::new(["Rpu", "Rpd"], &pads, outputs, parameters, params, sim, component)?;
    let nrst = pad_drivers.of("NRST");
    Ok((pad_drivers, nrst))
}

impl From<&'static Description> for Config {
    fn from(device: &'static Description) -> Config {
        Config::new(device)
    }
}

/// The STM8 core as the core of a [`Machine`], with the peripherals that it
/// takes its interrupt priorities and activation level from.
#[derive(Clone, Debug)]
pub struct Processor {
    pub cpu: Cpu,
    /// What the step in progress waits for the chip to do.
    waiting: Option<Waiting>,
    itc: PeripheralId,
    cfg: PeripheralId,
    /// The FLASH, which programs the flash and the data EEPROM.
    flash: Option<PeripheralId>,
    /// CLK, whose REGAH sets the wakeup time from Active-halt mode.
    clk: Option<PeripheralId>,
    /// The AWU, whose AWUEN has HALT enter Active-halt mode.
    awu: Option<PeripheralId>,
    /// The instruction being executed was fetched from RAM.
    from_ram: bool,
    /// Where EXTI's registers start, if the chip has it.
    exti: Option<u32>,
    /// ITC_SPR1 to ITC_SPR8 as the last step took them.
    priorities: [u8; 8],
    wake_up_times: halt::Times,
    /// The interrupt request lines that wake the chip from Halt mode.
    wake_halt: u64,
    /// The interrupt request lines that wake the chip from Active-halt
    /// mode.
    wake_active_halt: u64,
    /// Where the core stands in Halt or Active-halt mode, while it is in
    /// it.
    halted: Option<Halted>,
    /// The interrupt requests as the last step took them.
    lines: u64,
}

/// What a step of the core waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Waiting {
    /// The core does, with the answer.
    Cpu,
    /// The finding of a read of RAM at the address that nothing has
    /// written: the core carries on with what the RAM holds.
    Unwritten(u32),
    /// The peripherals hearing that the core entered a handler.
    Entered,
    /// The peripherals hearing that the core halted.
    Halted,
    /// The peripherals hearing that the core woke, before they hear that it
    /// entered the handler for the IRQ.
    Woken(u32),
}

/// The unique ID of a chip whose test chooses none.
///
/// It has 1 for each co-ordinate on the wafer and the wafer's number, and a
/// lot that is made up. The datasheets give the fields but not how the
/// lot's number is written, so it is ASCII here, as on the STM32s.
pub const UNIQUE_ID: [u8; 12] = *b"\x01\x00\x01\x00\x01SIM0000";

/// A memory the core reaches at once.
#[derive(Clone, Debug)]
struct Region {
    kind: MemoryKind,
    start: u32,
    bytes: Vec<u8>,
    /// Which bytes hold a known value: for RAM, those written since
    /// power-on, and among the option bytes, those that are not reserved.
    written: Vec<bool>,
}

/// The memories of a chip.
#[derive(Clone, Debug)]
pub struct Memory {
    regions: Vec<Region>,
}

impl Memory {
    /// The memories of `device`: RAM that nothing has written, flash and
    /// EEPROM erased, the option bytes as shipped and the unique ID `id`.
    fn new(device: &Description, id: &[u8]) -> Memory {
        let regions = device.memories.iter().map(|memory| {
            let size = memory.size as usize;
            let bytes = match memory.kind {
                MemoryKind::UniqueId => id.to_vec(),
                _ => vec![0; size],
            };
            let known = matches!(
                memory.kind,
                MemoryKind::Flash | MemoryKind::Eeprom | MemoryKind::UniqueId
            );
            Region { kind: memory.kind, start: memory.start, bytes, written: vec![known; size] }
        });
        let mut memory = Memory { regions: regions.collect() };
        for option in &device.options {
            let (region, offset) = memory.find_mut(option.addr).expect("an option byte is memory");
            region.bytes[offset] = option.shipped;
            region.written[offset] = true;
        }
        memory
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

    /// Read RAM, flash, EEPROM or an option byte without side effects, for
    /// tests and debuggers. `None` where there is none.
    pub fn peek(&self, addr: u32) -> Option<u8> {
        match self.find(addr)? {
            (Region { kind: MemoryKind::Unmodelled(_), .. }, _) => None,
            (region, offset) if reserved(region, offset) => None,
            (region, offset) => Some(region.bytes[offset]),
        }
    }

    /// Whether `addr` is in flash, the data EEPROM or an option byte.
    fn programmable(&self, addr: u32) -> bool {
        self.find(addr).is_some_and(|(region, offset)| {
            matches!(region.kind, MemoryKind::Flash | MemoryKind::Eeprom | MemoryKind::Option)
                && !reserved(region, offset)
        })
    }

    /// Whether `addr` is in RAM.
    fn is_ram(&self, addr: u32) -> bool {
        self.find(addr).is_some_and(|(region, _)| region.kind == MemoryKind::Ram)
    }

    /// The addresses of `size` from `addr`, if all of them are RAM, flash,
    /// EEPROM or option bytes.
    fn span(&self, addr: u32, size: Size) -> Option<Range<u32>> {
        let span = addr..addr.checked_add(size.bytes())?;
        span.clone().all(|addr| self.peek(addr).is_some()).then_some(span)
    }
}

/// Whether the byte at `offset` in `region` is a reserved option byte.
fn reserved(region: &Region, offset: usize) -> bool {
    region.kind == MemoryKind::Option && !region.written[offset]
}

/// What a write of the unique ID faults with.
const UNIQUE_ID_WRITE: ComponentFault =
    ComponentFault::Unmodelled { what: "a write of the unique ID" };

/// What an access to a reserved option byte faults with.
const RESERVED: ComponentFault =
    ComponentFault::Unmodelled { what: "an access to a reserved option byte" };

impl CoreMemory for Memory {
    /// Put the segments into flash, the EEPROM or the option bytes. A
    /// segment that falls on anything else, on a reserved option byte, or
    /// on more than one memory, does not fit.
    fn load(&mut self, segments: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        for segment in segments {
            let out = LoadError::OutOfRange { addr: segment.addr, len: segment.data.len() };
            let Some((region, offset)) = self.find_mut(segment.addr) else { return Err(out) };
            let span = offset..offset + segment.data.len();
            if !matches!(region.kind, MemoryKind::Flash | MemoryKind::Eeprom | MemoryKind::Option)
                || span.end > region.bytes.len()
                || span.clone().any(|offset| reserved(region, offset))
            {
                return Err(out);
            }
            region.bytes[span].copy_from_slice(&segment.data);
        }
        Ok(())
    }

    /// Nothing has written the RAM.
    fn power_off(&mut self) {
        for region in &mut self.regions {
            if region.kind == MemoryKind::Ram {
                region.bytes.fill(0);
                region.written.fill(false);
            }
        }
    }

    /// The STM8 is big-endian: the byte at `addr` is the most significant.
    /// PM0044 rev 3, section 4.2.
    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        let span = self.span(addr, size)?;
        Some(span.fold(0, |value, addr| value << 8 | u32::from(self.peek(addr).unwrap())))
    }

    /// The FLASH reads flash, the data EEPROM and the option bytes, which
    /// it programs.
    fn master_read(&mut self, addr: u32, size: Size) -> Option<Result<u32, ComponentFault>> {
        let value = self.debug_read(addr, size)?;
        Some(match self.programmable(addr) {
            true => Ok(value),
            false => Err(ComponentFault::Unmodelled { what: "a bus master's access to RAM" }),
        })
    }

    /// The FLASH writes flash, the data EEPROM and the option bytes, as it
    /// programs them.
    fn master_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.span(addr, size)?;
        if !self.programmable(addr) {
            return Some(Err(ComponentFault::Unmodelled { what: "a bus master's access to RAM" }));
        }
        self.debug_write(addr, size, value)
    }

    /// A debugger writes flash, EEPROM and the option bytes too, as a
    /// programmer does.
    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        let span = self.span(addr, size)?;
        if span.clone().any(|addr| self.find(addr).unwrap().0.kind == MemoryKind::UniqueId) {
            return Some(Err(UNIQUE_ID_WRITE));
        }
        let last = span.end - 1;
        for addr in span {
            let (region, offset) = self.find_mut(addr).unwrap();
            region.bytes[offset] = (value >> (8 * (last - addr))) as u8;
            region.written[offset] = true;
        }
        Some(Ok(()))
    }
}

/// The core's bus on the chip: memory answers at once, and the rest is
/// left to the chip. A write to flash, the data EEPROM or an option byte is
/// the FLASH's to program.
struct ChipBus<'a> {
    mem: &'a mut Memory,
    /// What the FLASH keeps the core from.
    busy: flash::Busy,
    /// The instruction runs from RAM.
    from_ram: bool,
}

impl ChipBus<'_> {
    /// What a read of `region` faults with while the FLASH programs. RM0016
    /// rev 14 section 4.6.1 lets the core read the program memory while it
    /// programs the data EEPROM with read-while-write, and "Data memory
    /// cannot be read while writing to the program memory". It says nothing
    /// of reading the data EEPROM while it is programmed, nor the option
    /// bytes, which are in its array (section 4.4.1).
    fn unreadable(&self, region: &Region) -> Option<ComponentFault> {
        match region.kind {
            MemoryKind::Flash if self.busy.program => Some(ComponentFault::Unmodelled {
                what: "a read of the program memory while it cannot be read for programming",
            }),
            MemoryKind::Eeprom | MemoryKind::Option if self.busy.data => {
                Some(ComponentFault::Unmodelled {
                    what: "a read of the data EEPROM or the option bytes while a memory is being \
                       programmed",
                })
            }
            _ => None,
        }
    }
}

impl Bus for ChipBus<'_> {
    fn fetch(&mut self, addr: u32) -> Result<u8, ComponentFault> {
        match self.mem.find(addr) {
            Some((Region { kind: MemoryKind::Unmodelled(what), .. }, _)) => {
                Err(ComponentFault::Unmodelled { what })
            }
            Some((region, offset)) if reserved(region, offset) => Err(RESERVED),
            Some((region, offset)) if !region.written[offset] => Err(ComponentFault::Undefined {
                what: "an instruction fetched from RAM nothing has written",
            }),
            Some((region, offset)) => match self.unreadable(region) {
                Some(fault) => Err(fault),
                None => Ok(region.bytes[offset]),
            },
            None => Err(ComponentFault::BadProgramAddress { word_addr: addr }),
        }
    }

    /// A read of RAM that nothing has written is left to the chip too, as
    /// [`Processor::step`] reports it.
    fn read(&mut self, addr: u32) -> Result<Answer<u8>, ComponentFault> {
        match self.mem.find(addr) {
            Some((Region { kind: MemoryKind::Unmodelled(what), .. }, _)) => {
                Err(ComponentFault::Unmodelled { what })
            }
            Some((region, offset)) if reserved(region, offset) => Err(RESERVED),
            Some((region, offset)) if !region.written[offset] => Ok(Answer::Io),
            Some((region, offset)) => match self.unreadable(region) {
                Some(fault) => Err(fault),
                None => Ok(Answer::Now(region.bytes[offset])),
            },
            None => Ok(Answer::Io),
        }
    }

    /// CLR of RAM that nothing has written is how firmware clears it.
    fn read_unused(&mut self, addr: u32) -> Result<Answer<u8>, ComponentFault> {
        match self.mem.find(addr) {
            Some((region, offset)) if matches!(region.kind, MemoryKind::Ram) => {
                Ok(Answer::Now(region.bytes[offset]))
            }
            _ => self.read(addr),
        }
    }

    fn write(&mut self, addr: u32, value: u8) -> Result<Answer<()>, ComponentFault> {
        let Some((region, offset)) = self.mem.find_mut(addr) else { return Ok(Answer::Io) };
        if reserved(region, offset) {
            return Err(RESERVED);
        }
        match region.kind {
            MemoryKind::Ram => {
                region.bytes[offset] = value;
                region.written[offset] = true;
                Ok(Answer::Now(()))
            }
            // RM0016 rev 14 section 4.6.4: "Block program operations to the
            // main program memory have to be executed totally from RAM", and
            // "the data loading phase" of the data EEPROM's.
            MemoryKind::Flash | MemoryKind::Eeprom | MemoryKind::Option
                if self.busy.loading && !self.from_ram =>
            {
                Err(ComponentFault::Undefined {
                    what: "loading a block of the flash or data EEPROM other than from RAM, \
                           which RM0016 rev 14 section 4.6.4 forbids",
                })
            }
            MemoryKind::Flash | MemoryKind::Eeprom | MemoryKind::Option => Ok(Answer::Io),
            // DS6120 rev 15 section 9: "The 96 bits of the identifier can
            // never be altered by the user". What a write does is not given.
            MemoryKind::UniqueId => Err(UNIQUE_ID_WRITE),
            MemoryKind::Unmodelled(what) => Err(ComponentFault::Unmodelled { what }),
        }
    }
}

impl Processor {
    /// What the FLASH keeps the core from now.
    fn busy(&self, chip: &Chip) -> flash::Busy {
        let Some(id) = self.flash else { return flash::Busy::default() };
        chip.io.peripherals.typed::<flash::Flash>(id).regs(flash::Regs::busy)
    }

    /// Give the core the interrupt requests `lines`, with the priorities
    /// and activation level that the chip's registers hold now. "During
    /// block programming, interrupts are masked by hardware" (RM0016 rev 14
    /// section 4.6.4).
    fn inputs_take(&mut self, lines: u64, chip: &Chip) -> Result<(), ComponentFault> {
        let peripherals = &chip.io.peripherals;
        self.priorities = peripherals.typed::<Itc>(self.itc).priorities();
        self.cpu.al_set(peripherals.typed::<Cfg>(self.cfg).al());
        self.lines = lines;
        let lines = if self.busy(chip).interrupts { 0 } else { lines };
        let lines = match self.halted {
            Some(halted) => self.lines_halt(halted, lines, chip)?,
            None => lines,
        };
        let pending = itc_lines(lines);
        self.cpu.requests_set(Requests { pending, priorities: self.priorities });
        Ok(())
    }

    /// The requests that the core sees in Halt or Active-halt mode, given
    /// `lines`: none until one that wakes the chip has waited tWU(H) or
    /// tWU(AH), and then those that wake it. See [`crate::halt`].
    fn lines_halt(
        &mut self,
        halted: Halted,
        lines: u64,
        chip: &Chip,
    ) -> Result<u64, ComponentFault> {
        Ok(match halted {
            Halted::Asleep(mode) if lines & self.wake(mode) != 0 => {
                self.halted = Some(Halted::Waking(mode, self.woken_at(mode, chip)));
                0
            }
            Halted::Waking(mode, at) if self.cpu.now() >= at => {
                let waking = lines & self.wake(mode);
                if waking == 0 {
                    return Err(ComponentFault::Unmodelled {
                        what: "a wakeup from Halt mode whose interrupt request went away",
                    });
                }
                waking
            }
            Halted::Asleep(_) | Halted::Waking(..) => 0,
        })
    }

    /// The interrupt request lines that wake the chip from `mode`.
    fn wake(&self, mode: Mode) -> u64 {
        match mode {
            Mode::Halt => self.wake_halt,
            Mode::ActiveHalt => self.wake_active_halt,
        }
    }

    /// The cycle at which the core takes the interrupt that wakes the chip
    /// from `mode` now: tWU(H) later, or the first LSI edge at or after
    /// tWU(AH). See [`crate::halt`].
    fn woken_at(&self, mode: Mode, chip: &Chip) -> u64 {
        let peripherals = &chip.io.peripherals;
        let flash = |operating: fn(&flash::Regs) -> bool| {
            self.flash.is_some_and(|id| peripherals.typed::<flash::Flash>(id).regs(operating))
        };
        let clock = chip.clock();
        let now = clock.time_of_edge(self.cpu.now());
        let at = match mode {
            Mode::Halt => now + self.wake_up_times.halt(flash(flash::Regs::operating_in_halt)),
            Mode::ActiveHalt => {
                let clk = self.clk.map(|id| peripherals.typed::<Clk>(id));
                let regulator_off =
                    clk.is_some_and(|clk| clk.regs(clk::Regs::regulator_off_in_active_halt));
                let operating = flash(flash::Regs::operating_in_active_halt);
                let ready = now + self.wake_up_times.active_halt(regulator_off, operating);
                let lsi = chip.domains().clock(chip.shared::<Shared>().domains.lsi);
                assert!(lsi.stopped().is_none(), "the LSI runs in Active-halt mode");
                lsi.time_of_edge(lsi.edge_at_or_after(ready))
            }
        };
        clock.edge_at_or_after(at)
    }

    /// Whether the AWU's AWUEN is set, for HALT to enter Active-halt mode.
    fn awu_enabled(&self, chip: &Chip) -> bool {
        self.awu
            .is_some_and(|id| chip.io.peripherals.typed::<awu::Awu>(id).regs(awu::Regs::enabled))
    }

    /// Whether the core takes an interrupt of `lines`, with the priorities
    /// that the last step took.
    fn would_take(&mut self, lines: u64) -> bool {
        self.cpu.requests_set(Requests { pending: itc_lines(lines), priorities: self.priorities });
        self.cpu.next_interrupt().is_some()
    }

    /// Whether a write to `addr` is to EXTI_CR1 or EXTI_CR2 while the core
    /// is below interrupt level 3, I1 and I0 both 1. RM0016 rev 14,
    /// sections 6.9.3 and 6.9.4: the sensitivity bits "can only be written"
    /// at level 3. TLIS can be written at any level, but TLI is not
    /// modelled.
    fn writes_exti_early(&self, addr: u32) -> bool {
        let level_3 = I1 | I0;
        self.exti.is_some_and(|base| (base..=base + 1).contains(&addr))
            && self.cpu.registers().cc & level_3 != level_3
    }

    /// What a step of the core comes to for the chip. A step that waits
    /// to read RAM waits for the finding of a read of RAM that nothing has
    /// written.
    fn step(&mut self, step: Step, mem: &Memory) -> Result<CoreStep, ComponentFault> {
        Ok(match step {
            Step::Ran(_) => CoreStep::Running,
            Step::Entered { irq, .. } if self.halted.take().is_some() => {
                self.waiting = Some(Waiting::Woken(irq));
                CoreStep::Waiting(self.cpu.now(), Request::Sleep(None))
            }
            Step::Entered { irq, .. } => {
                self.waiting = Some(Waiting::Entered);
                CoreStep::Waiting(self.cpu.now(), Request::Acknowledge(irq))
            }
            Step::Asleep => CoreStep::Idle(1),
            Step::Illegal { .. } => {
                CoreStep::Waiting(self.cpu.now(), Request::Reset("an illegal opcode reset (RST)"))
            }
            Step::Waiting { cycle, access: Access::Read(addr) } if mem.is_ram(addr) => {
                self.waiting = Some(Waiting::Unwritten(addr));
                CoreStep::Waiting(cycle, Request::Report(FindingKind::UnwrittenMemory, BY))
            }
            Step::Waiting { access: Access::Write(addr, _), .. }
                if self.writes_exti_early(addr) =>
            {
                return Err(ComponentFault::Undefined {
                    what: "a write to EXTI_CR1 or EXTI_CR2 below interrupt level 3, \
                           which RM0016 rev 14 forbids",
                });
            }
            Step::Waiting { cycle, access } => {
                self.waiting = Some(Waiting::Cpu);
                let access = match access {
                    Access::Read(addr) => IoAccess::Read(addr, Size::Byte),
                    Access::Write(addr, value) => IoAccess::Write(addr, Size::Byte, value.into()),
                };
                CoreStep::Waiting(cycle, Request::Access(access))
            }
        })
    }

    /// What a step that did not wait for the chip comes to. One that
    /// jumped to itself without touching the stack changes nothing, as it
    /// touched only memory: its repetitions can be skipped, in whole
    /// repetitions, until an interrupt. HALT has the peripherals hear that
    /// the core halted, in Halt mode or, with the AWU enabled, Active-halt
    /// mode.
    fn ran(
        &mut self,
        step: Step,
        before: Registers,
        mem: &Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        match self.cpu.sleeping() {
            Some(Sleep::Halt) if self.halted.is_none() && self.clk.is_none() => {
                return Err(ComponentFault::Unmodelled {
                    what: "HALT on a chip without a CLK, which stops fMASTER",
                });
            }
            Some(Sleep::Halt) if self.halted.is_none() => {
                let mode = if self.awu_enabled(chip) { Mode::ActiveHalt } else { Mode::Halt };
                if self.would_take(self.lines & !self.wake(mode)) {
                    return Err(ComponentFault::Unmodelled {
                        what: "HALT with an interrupt pending that cannot wake the chip from \
                               Halt mode, which RM0016 rev 14 section 6.3 has wake it",
                    });
                }
                self.halted = Some(Halted::Asleep(mode));
                self.waiting = Some(Waiting::Halted);
                let sleep = Request::Sleep(Some(mode.code()));
                return Ok(CoreStep::Waiting(self.cpu.now(), sleep));
            }
            Some(Sleep::Wait) if self.awu_enabled(chip) => {
                return Err(ComponentFault::Unmodelled {
                    what: "WFI with the AWU enabled, which wakes the chip from Wait mode \
                           (AWU_CSR.AWUEN)",
                });
            }
            _ => {}
        }
        let after = self.cpu.registers();
        match step {
            Step::Ran(cycles) if after.pc == before.pc && after.sp == before.sp => {
                Ok(CoreStep::Idle(u64::from(cycles) * self.cpu.divider()))
            }
            _ => self.step(step, mem),
        }
    }
}

/// The nets of the peripheral outputs that a model drives, each a net of its
/// own that the port of its pin watches.
fn output_nets(device: &Description, sim: &mut Builder) -> BTreeMap<String, NetId> {
    let mut outputs = BTreeMap::new();
    let uarts = device.peripherals.iter().filter(|p| uart::Kind::of(&p.kind).is_some());
    for peripheral in uarts {
        let name = format!("{}.TX", peripheral.name);
        outputs.insert(name.clone(), sim.net_add(name));
    }
    let spis = device.peripherals.iter().filter(|p| p.kind == "spi");
    for peripheral in spis {
        for signal in ["SCK", "MOSI", "MISO"] {
            let name = format!("{}.{signal}", peripheral.name);
            outputs.insert(name.clone(), sim.net_add(name));
        }
    }
    for peripheral in device.peripherals.iter().filter(|p| p.kind == "beep") {
        let name = format!("{}.BEEP", peripheral.name);
        outputs.insert(name.clone(), sim.net_add(name));
    }
    for peripheral in device.peripherals.iter().filter(|p| p.kind == "clk") {
        let name = format!("{}.CCO", peripheral.name);
        outputs.insert(name.clone(), sim.net_add(name));
    }
    for peripheral in device.peripherals.iter().filter(|p| p.kind == "i2c") {
        for signal in ["SCL", "SDA"] {
            let name = format!("{}.{signal}", peripheral.name);
            outputs.insert(name.clone(), sim.net_add(name));
        }
    }
    for peripheral in &device.peripherals {
        let Some(kind) = tim2::Kind::of(&peripheral.kind, peripheral.variant.as_deref()) else {
            continue;
        };
        let complementary = (0..kind.complementary())
            .map(|index| tim2::Kind::complementary_signal(&peripheral.name, index));
        for name in (0..kind.channels())
            .map(|index| tim2::Kind::signal(&peripheral.name, index))
            .chain(complementary)
        {
            outputs.insert(name.clone(), sim.net_add(name));
        }
    }
    outputs
}

/// Where a model's functions are: the pin that carries each, by the AFR bits.
type Routes<'a> = &'a dyn Fn(&str) -> Result<Route, String>;

/// Put each peripheral of `clocked` in its clock domain, and return the
/// domains of the LSI, of `lsi_hz`, of fMASTER and of the gates, with `clk` if
/// the chip has a CLK to open and close them. RM0016 rev 14, section 9.5 and
/// figure 20.
///
/// The LSI is an oscillator of its own, stopped until a peripheral needs it.
///
/// fMASTER is a domain under the chip's clock, which goes on through Halt
/// and Active-halt mode, and each gate that a peripheral has is one under
/// fMASTER's. Without a CLK, nothing stops fMASTER, which HALT then faults
/// for, and every peripheral but the LSI's is on the chip's clock.
fn place(
    chip: &mut Chip,
    clocked: &[(PeripheralId, &PeripheralDescription)],
    lsi_hz: u64,
    clk: bool,
) -> ClockDomains {
    let lsi = chip.oscillator_add(lsi_hz, false);
    for &(id, _) in clocked.iter().filter(|(_, peripheral)| on_lsi(&peripheral.kind)) {
        chip.place(id, lsi);
    }
    let mut domains = ClockDomains { lsi, master: None, gates: Default::default() };
    if !clk {
        return domains;
    }
    let master = chip.domain_add(DomainId::CHIP, true);
    domains.master = Some(master);
    for &(id, peripheral) in clocked {
        if !on_master(&peripheral.kind) {
            continue;
        }
        let domain = match peripheral.gate {
            Some(gate) => *domains.gates[gate.register][usize::from(gate.bit)]
                .get_or_insert_with(|| chip.domain_add(master, true)),
            None => master,
        };
        chip.place(id, domain);
    }
    domains
}

/// Whether a peripheral of `kind` runs on fMASTER, which Halt and
/// Active-halt mode stop. RM0016 rev 14, section 10.2.2: "the CPU and all
/// the peripherals clocked by fMASTER or by derived clocks are disabled".
///
/// The others, but for those of [`on_lsi`], stay on the chip's clock. EXTI
/// and the ITC wake the chip, and the ports pass their pins on to EXTI. CLK
/// starts fMASTER again.
fn on_master(kind: &str) -> bool {
    !matches!(kind, "exti" | "itc" | "gpio" | "clk") && !on_lsi(kind)
}

/// Whether a peripheral of `kind` counts the LSI, which runs on in
/// Active-halt mode. RM0016 rev 14, sections 9.1.3 and 10.2.3.
fn on_lsi(kind: &str) -> bool {
    matches!(kind, "awu" | "iwdg" | "beep")
}

/// TIM1, TIM2 or TIM3, as `kind` says.
fn new_timer(
    peripheral: &PeripheralDescription,
    kind: tim2::Kind,
    sim: &mut Builder,
    outputs: &BTreeMap<String, NetId>,
    route: Routes,
) -> Result<tim2::Timer, String> {
    let name = &peripheral.name;
    let (Some(gate), Some(update), Some(capture_compare)) =
        (peripheral.gate, peripheral.interrupt("update"), peripheral.interrupt("capture_compare"))
    else {
        return Err(format!("{name} needs a gate and two interrupts"));
    };
    let mut drivers = Vec::new();
    let mut inputs: [Route; 4] = Default::default();
    for (index, input) in inputs.iter_mut().enumerate().take(kind.channels()) {
        let signal = tim2::Kind::signal(name, index);
        drivers.push(sim.driver_add(outputs[&signal], INTERNAL));
        *input = route(&signal)?;
    }
    let drivers_n: Vec<_> = (0..kind.complementary())
        .map(|index| {
            sim.driver_add(outputs[&tim2::Kind::complementary_signal(name, index)], INTERNAL)
        })
        .collect();
    let (bkin, etr) = match kind.complementary() {
        0 => (Route::default(), Route::default()),
        _ => (route(&format!("{name}.BKIN"))?, route(&format!("{name}.ETR"))?),
    };
    let irqs = [update, capture_compare];
    let reads = tim2::Pins { inputs, bkin, etr };
    let drivers = [&drivers[..], &drivers_n[..]];
    Ok(tim2::new(kind, peripheral.base, gate, irqs, drivers, reads))
}

/// The SPI.
fn new_spi(
    peripheral: &PeripheralDescription,
    sim: &mut Builder,
    outputs: &BTreeMap<String, NetId>,
    route: Routes,
) -> Result<spi::Spi, String> {
    let name = &peripheral.name;
    let (Some(gate), Some(irq)) = (peripheral.gate, peripheral.interrupt("global")) else {
        return Err(format!("{name} needs a gate and an interrupt"));
    };
    let mut output = |signal: &str| {
        let function = format!("{name}.{signal}");
        Ok::<_, String>((sim.driver_add(outputs[&function], INTERNAL), route(&function)?))
    };
    let (sck, sck_pin) = output("SCK")?;
    let (mosi, mosi_pin) = output("MOSI")?;
    let (miso, miso_pin) = output("MISO")?;
    let nss_pin = route(&format!("{name}.NSS"))?;
    let pins = spi::Pins { sck, mosi, miso, sck_pin, mosi_pin, miso_pin, nss_pin };
    let Some(spi) = spi::new(peripheral.base, gate, irq, pins) else {
        return Err(format!("{name}'s SCK, MOSI or MISO is on no pin"));
    };
    Ok(spi)
}

/// The I2C interface.
fn new_i2c(
    peripheral: &PeripheralDescription,
    sim: &mut Builder,
    outputs: &BTreeMap<String, NetId>,
    route: Routes,
) -> Result<i2c::I2c, String> {
    let name = &peripheral.name;
    let (Some(gate), Some(irq), Some(pec)) = (
        peripheral.gate,
        peripheral.interrupt("global"),
        i2c::variant(peripheral.variant.as_deref()),
    ) else {
        return Err(format!("{name} needs a variant, a gate and an interrupt"));
    };
    let mut line = |signal: &str| {
        let function = format!("{name}.{signal}");
        Ok::<_, String>((sim.driver_add(outputs[&function], INTERNAL), route(&function)?))
    };
    let (scl, scl_pin) = line("SCL")?;
    let (sda, sda_pin) = line("SDA")?;
    let pins = i2c::Pins { scl, sda, scl_pin, sda_pin };
    let Some(i2c) = i2c::new(peripheral.base, pec, gate, irq, pins) else {
        return Err(format!("{name}'s SCL or SDA is on no pin"));
    };
    Ok(i2c)
}

/// The clock controller, of the kind its variant names, requesting its
/// interrupt, with `lsi_en`, the option bit that lets the LSI be the master
/// clock, and its clock output on `cco`.
fn new_clk(
    peripheral: &PeripheralDescription,
    lsi_en: Option<OptionBit>,
    cco: clk::output::Pin,
) -> Result<Clk, String> {
    let name = &peripheral.name;
    let Some(kind) = clk::Kind::of(peripheral.variant.as_deref()) else {
        return Err(format!("{name} names no kind of CLK"));
    };
    let Some(irq) = peripheral.interrupt("global") else {
        return Err(format!("{name} needs an interrupt"));
    };
    Ok(clk::new(peripheral.base, irq, kind, lsi_en, cco))
}

/// The nets of OSCIN and OSCOUT among `pins`, if the package has both, with
/// the chip's ground.
fn oscillator_pins(
    device: &Description,
    pins: &BTreeMap<String, NetId>,
    ground: NetId,
) -> Option<oscillator::Pins> {
    let net = |signal: &str| {
        let carries = |pad: &&PadDescription| pad.functions.iter().any(|name| name == signal);
        pins.get(&device.pads.iter().find(carries)?.name).copied()
    };
    let [input, output] = gpio::OSCILLATOR;
    Some(oscillator::Pins { input: net(input)?, output: net(output)?, ground })
}

/// The AWU, behind its gate, requesting its interrupt.
fn new_awu(peripheral: &PeripheralDescription) -> Result<awu::Awu, String> {
    let (Some(gate), Some(irq)) = (peripheral.gate, peripheral.interrupt("global")) else {
        return Err(format!("{} needs a gate and an interrupt", peripheral.name));
    };
    Ok(awu::new(peripheral.base, gate, irq))
}

/// TIM4, in the layout its variant names.
fn new_tim4(peripheral: &PeripheralDescription) -> Result<tim4::Tim4, String> {
    let name = &peripheral.name;
    let Some(layout) = tim4::Layout::of(peripheral.variant.as_deref()) else {
        return Err(format!("{name} names no layout of TIM4"));
    };
    let (Some(gate), Some(irq)) = (peripheral.gate, peripheral.interrupt("update")) else {
        return Err(format!("{name} needs a gate and an update interrupt"));
    };
    Ok(tim4::new(peripheral.base, layout, gate, irq))
}

/// The ADC that `peripheral` describes, with its reference and supply on
/// `supplies`, tSTAB of `t_stab`, and its channels on the pins that `route`
/// gives by function.
fn new_adc(
    peripheral: &PeripheralDescription,
    supplies: adc::Supplies,
    t_stab: Time,
    route: &dyn Fn(&str) -> Result<Route, String>,
) -> Result<adc::Adc, String> {
    let name = &peripheral.name;
    let kind = adc::Kind::of(&peripheral.kind).expect("the kind of an ADC");
    let (Some(gate), Some(irq)) = (peripheral.gate, peripheral.interrupt("global")) else {
        return Err(format!("{name} needs a gate and an interrupt"));
    };
    let channels = (0..16).map(|channel| route(&format!("{name}.AIN{channel}")));
    let channels = channels.collect::<Result<_, _>>()?;
    Ok(adc::new(peripheral, kind, gate, irq, channels, supplies, t_stab))
}

/// The nets of the ADC's reference and analog supply, with the supply pins on
/// `nets` and the others on `rails`: VREF+ and
/// VREF- on a package with them, VDDA and VSSA on one with those, and VDD
/// and VSS on the others. RM0016 rev 14 table 72.
fn adc_supplies(
    device: &Description,
    nets: &BTreeMap<String, NetId>,
    rails: Option<Rails>,
) -> adc::Supplies {
    // The net of the first of `names` that the package has, if its pin is
    // on one: of the board, or the rail of a supply or ground.
    let net = |names: &[&str], rail: Option<NetId>| {
        let has = |name: &&str| device.supplies.iter().find(|supply| supply.name == *name);
        let supply = names.iter().find_map(has)?;
        let on_rail = matches!(supply.kind, Supply::Positive | Supply::Ground);
        nets.get(&supply.pin).copied().or(rail.filter(|_| on_rail))
    };
    let (vcc, gnd) = (rails.map(|rails| rails.vcc), rails.map(|rails| rails.gnd));
    adc::Supplies {
        vref_plus: net(&["VREF+", "VDDA", "VDD"], vcc),
        vref_minus: net(&["VREF-", "VSSA", "VSS"], gnd),
        vdda: net(&["VDDA", "VDD"], vcc),
        vssa: net(&["VSSA", "VSS"], gnd),
    }
}

/// A UART of kind `kind`, which receives from its RX pin, which `pin` gives
/// by the pad's name, unless the package has neither its RX nor its TX.
fn new_uart(
    peripheral: &PeripheralDescription,
    kind: uart::Kind,
    device: &Description,
    sim: &mut Builder,
    outputs: &BTreeMap<String, NetId>,
    pin: &dyn Fn(&str) -> Pin,
) -> Result<uart::Uart, String> {
    let name = &peripheral.name;
    let irqs = (peripheral.interrupt("tx"), peripheral.interrupt("rx"));
    let (Some(gate), (Some(tx_irq), Some(rx_irq))) = (peripheral.gate, irqs) else {
        return Err(format!("{name} needs a gate and two interrupts"));
    };
    let carrying = |signal: &str| {
        let function = format!("{name}.{signal}");
        let mut pads = device.pads.iter().filter(|pad| pad.functions.contains(&function));
        match (pads.next(), pads.next()) {
            (pad, None) => Ok(pad),
            _ => Err(format!("{function} is on more than one pin")),
        }
    };
    let rx = match (carrying("TX")?, carrying("RX")?) {
        (Some(_), Some(rx)) => Some(pin(&rx.name)),
        (None, None) => None,
        _ => return Err(format!("only one of {name}.TX and {name}.RX is on a pin")),
    };
    let tx = sim.driver_add(outputs[&format!("{name}.TX")], INTERNAL);
    let irqs = [tx_irq, rx_irq];
    Ok(uart::new(kind, peripheral.base, gate, irqs, tx, rx))
}

/// Times of the chip that its parameters give, beside those of the reset and
/// the oscillators.
struct Times {
    flash: flash::Times,
    halt: halt::Times,
    /// tSTAB of the ADCs.
    t_stab: Time,
}

impl Times {
    /// Those of a `device`, the component `component` of `sim`, as `params`
    /// choose its parameters. Or why its description does not give them.
    fn of(
        device: &Description,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Times, String> {
        let time = |symbol: &str| {
            let parameter = device.parameters.iter().find(|parameter| parameter.symbol == symbol);
            let limits = parameter.and_then(microsim_desc::Parameter::time);
            let limits =
                limits.ok_or_else(|| format!("it needs a checked parameter {symbol}, a time"))?;
            let value = params.value(symbol, &limits, sim, component);
            value.map_err(|error| format!("parameter {symbol}: {error}"))
        };
        let (flash, halt) = (flash::Times::of(&time)?, halt::Times::of(&time)?);
        Ok(Times { flash, halt, t_stab: time("tSTAB")? })
    }
}

/// The FLASH, and the address ranges of the memories it writes: flash, data
/// EEPROM and option bytes.
fn new_flash(
    peripheral: &PeripheralDescription,
    device: &Description,
    times: flash::Times,
    remap: &Remap,
) -> Result<(flash::Flash, [Range<u32>; 3]), String> {
    let name = &peripheral.name;
    let (Some(density), Some(irq)) =
        (flash::Density::of(peripheral.variant.as_deref()), peripheral.interrupt("global"))
    else {
        return Err(format!("{name} needs a density and an interrupt"));
    };
    let range = |kind| {
        let memory = device.memory(kind)?;
        Some(memory.start..memory.start + memory.size)
    };
    let (Some(program), Some(data), Some(option)) =
        (range(MemoryKind::Flash), range(MemoryKind::Eeprom), range(MemoryKind::Option))
    else {
        return Err(format!("{name} needs flash, a data EEPROM and option bytes"));
    };
    let ranges = [program.clone(), data.clone(), option.clone()];
    let options = device.options.clone();
    let memories = flash::Memories { program, data, option, options };
    Ok((flash::new(peripheral.base, density, times, irq, memories, remap.clone()), ranges))
}

impl Core for Processor {
    type Memory = Memory;
    type Config = Config;

    fn supplies(config: &Config) -> Vec<SupplyPin> {
        config.device.supplies.clone()
    }

    /// The chip adds a net to `sim` for each pin that `wiring` does not
    /// put on a net of the board, named like `PD5`.
    #[expect(clippy::too_many_lines, reason = "one match over the kinds of peripheral")]
    fn build(sim: &mut Builder, config: Config, wiring: Wiring) -> Result<Mcu, BuildError> {
        let Config { device, params, skip_start_up, unique_id } = config;
        let refuse = |why: String| BuildError::Config { chip: device.name.clone(), why };
        let component = sim.component();
        let reset_times =
            reset::Times::of(device, &params, skip_start_up, sim, component).map_err(refuse)?;
        let times = Times::of(device, &params, sim, component).map_err(refuse)?;
        let hsi = Hsi::of(device, &params, sim, component).map_err(refuse)?;
        let lsi = Lsi::of(device, &params, sim, component).map_err(refuse)?;
        let (pad_drivers, nrst_electricals) =
            pad_drivers(device, &params, sim, component).map_err(refuse)?;

        let remap = Remap::new(&device.pads);
        let mut peripherals = Peripherals::new();
        let mut map = AddressMap::new();
        let (mut itc, mut cfg, mut flash_id) = (None, None, None);
        let (mut clk, mut awu) = (None, None);
        // The part's pins: its pads, and NRST.
        let names = || device.pads.iter().map(|pad| &pad.name).chain(&device.nrst);
        if let Some(pin) = wiring.pads.keys().find(|&pin| names().all(|name| name != pin)) {
            let mut pins: Vec<String> = names().cloned().collect();
            pins.sort();
            let (chip, pin) = (device.name.clone(), pin.clone());
            return Err(BuildError::NoSuchPad(NoSuchPad { chip, pad: pin, pads: pins }));
        }
        // The pins on the board's nets. Each of the others gets a net of
        // its own as its port, or the reset, is built.
        let mut pins = wiring.pads;
        // The line of each port that EXTI has an interrupt for, from the port
        // to EXTI.
        let exti = device.peripherals.iter().find(|peripheral| peripheral.kind == "exti");
        let irqs = exti::PORTS.map(|port| exti.and_then(|exti| exti.interrupt(port)));
        let lines: [Option<NetId>; 5] = std::array::from_fn(|port| {
            irqs[port].map(|_| sim.net_add(format!("EXTI.{}", exti::PORTS[port])))
        });
        let line = |name: &str| {
            let port = exti::PORTS.iter().position(|port| *port == name)?;
            lines[port]
        };
        let outputs = output_nets(device, sim);
        let timer = |p: &PeripheralDescription| tim2::Kind::of(&p.kind, p.variant.as_deref());
        let mut exti_base = None;
        // The input of each port's pin, by its pad's name.
        let mut inputs: BTreeMap<String, InputId> = BTreeMap::new();
        // Each peripheral of the description, for its clock domain.
        let mut clocked = Vec::new();
        // The ports first, so that the pins have their nets.
        let (ports, others): (Vec<_>, Vec<_>) =
            device.peripherals.iter().partition(|peripheral| peripheral.kind == "gpio");
        for peripheral in ports.into_iter().chain(others) {
            let name = &peripheral.name;
            let pin = |pad: &str| Pin { net: pins[pad], input: inputs[pad] };
            // The pins that can carry a function, by the AFR bits.
            let route = |function: &str| remap.route(function, pin);
            if let Some(kind) = timer(peripheral) {
                let timer = new_timer(peripheral, kind, sim, &outputs, &route).map_err(refuse)?;
                let id = peripherals.push(name, timer);
                map.claim(peripheral.base, peripheral.last(), id);
                clocked.push((id, peripheral));
                continue;
            }
            let id = match (&peripheral.kind[..], uart::Kind::of(&peripheral.kind)) {
                ("itc", _) => *itc.insert(peripherals.push(name, Itc::new(peripheral.base))),
                ("cfg", _) => *cfg.insert(peripherals.push(name, Cfg::new())),
                ("rst", _) => peripherals.push(name, Rst::new(peripheral.base)),
                ("iwdg", _) => {
                    let hardware = device.option_bit("IWDG_HW");
                    peripherals.push(name, iwdg::new(peripheral.base, hardware))
                }
                ("wwdg", _) => {
                    let hardware = device.option_bit("WWDG_HW");
                    let halt = device.option_bit("WWDG_HALT");
                    peripherals.push(name, wwdg::new(peripheral.base, hardware, halt))
                }
                ("spi", _) => {
                    let spi = new_spi(peripheral, sim, &outputs, &route).map_err(refuse)?;
                    peripherals.push(name, spi)
                }
                ("i2c", _) => {
                    let i2c = new_i2c(peripheral, sim, &outputs, &route).map_err(refuse)?;
                    peripherals.push(name, i2c)
                }
                ("clk", _) => {
                    let lsi_en = device.option_bit("LSI_EN");
                    let net = outputs[&format!("{name}.CCO")];
                    let cco = clk::output::Pin { net, driver: sim.driver_add(net, INTERNAL) };
                    let new = new_clk(peripheral, lsi_en, cco).map_err(refuse)?;
                    *clk.insert(peripherals.push(name, new))
                }
                ("beep", _) => {
                    let function = format!("{name}.BEEP");
                    let driver = sim.driver_add(outputs[&function], INTERNAL);
                    let beep =
                        beep::new(peripheral.base, driver, route(&function).map_err(refuse)?);
                    peripherals.push(name, beep)
                }
                ("awu", _) => {
                    let new = new_awu(peripheral).map_err(refuse)?;
                    *awu.insert(peripherals.push(name, new))
                }
                ("gpio", _) => {
                    let line = line(name);
                    let given = (device, &pad_drivers);
                    let port = gpio::new(peripheral, given, &remap, line, &outputs, sim, &mut pins);
                    // Asked again, the inputs are the port's own.
                    for pad in device.pads.iter().filter(|pad| pad.port == *name) {
                        let input = gpio::input(sim, pins[&pad.name], &device.thresholds);
                        inputs.insert(pad.name.clone(), input);
                    }
                    peripherals.push(name, port.map_err(refuse)?)
                }
                ("tim4", _) => peripherals.push(name, new_tim4(peripheral).map_err(refuse)?),
                ("adc1" | "adc2", _) => {
                    let supplies = adc_supplies(device, &wiring.supplies, wiring.rails);
                    let adc =
                        new_adc(peripheral, supplies, times.t_stab, &route).map_err(refuse)?;
                    peripherals.push(name, adc)
                }
                (_, Some(kind)) => {
                    let uart = new_uart(peripheral, kind, device, sim, &outputs, &pin);
                    peripherals.push(name, uart.map_err(refuse)?)
                }
                ("flash", _) => {
                    let flash = new_flash(peripheral, device, times.flash, &remap);
                    let (flash, ranges) = flash.map_err(refuse)?;
                    let id = peripherals.push(name, flash);
                    // The core's writes to the memories go to the FLASH.
                    for memory in ranges {
                        map.claim(memory.start, memory.end - 1, id);
                    }
                    *flash_id.insert(id)
                }
                ("exti", _) => {
                    exti_base = Some(peripheral.base);
                    peripherals.push(name, exti::new(peripheral.base, irqs, lines))
                }
                _ => peripherals.push(name, Unmodelled::new(peripheral)),
            };
            map.claim(peripheral.base, peripheral.last(), id);
            clocked.push((id, peripheral));
        }
        // Every package of the STM8S has NRST.
        let Some(pad) = &device.nrst else {
            return Err(refuse("it has no NRST pin".to_owned()));
        };
        let nrst = *pins.entry(pad.clone()).or_insert_with(|| sim.net_add(pad));
        let reset = reset::new(sim, nrst, nrst_electricals, &device.thresholds, reset_times);
        peripherals.push("RESET", reset);
        let (Some(itc), Some(cfg)) = (itc, cfg) else {
            return Err(refuse("it needs an ITC and a CFG".to_owned()));
        };

        let mut chip = Chip::new(Io::new(peripherals, map), hsi.rate.derived(RESET_HZ));
        let domains = place(&mut chip, &clocked, lsi.hz, clk.is_some());
        let oscillator = wiring.rails.and_then(|rails| oscillator_pins(device, &pins, rails.gnd));
        let oscin = oscillator.map(|pins| gpio::input(sim, pins.input, &device.thresholds));
        let shared = Shared::new(hsi, lsi, domains, oscillator, oscin);
        let chip = chip.with_shared(SharedState::new(shared));
        let cpu = Cpu::new(crate::Config { sp_reset: device.sp_reset, vectors: VECTORS });
        let processor = Processor {
            cpu,
            waiting: None,
            itc,
            cfg,
            flash: flash_id,
            clk,
            awu,
            from_ram: false,
            exti: exti_base,
            priorities: [0xFF; 8],
            wake_up_times: times.halt,
            wake_halt: wake_lines(device, halt::HALT_NAME),
            wake_active_halt: wake_lines(device, halt::ACTIVE_HALT_NAME),
            halted: None,
            lines: 0,
        };
        let memory = Memory::new(device, unique_id.as_deref().unwrap_or(&UNIQUE_ID));
        Ok(Machine::new(device.name.clone(), processor, memory, chip, pins))
    }

    fn now(&self) -> u64 {
        self.cpu.now()
    }

    fn reset(&mut self, _: &mut Memory) {
        self.waiting = None;
        self.halted = None;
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
        self.inputs_take(lines, chip)?;
        let shared = chip.shared::<Shared>();
        // fCPU's edges are in fMASTER's cycles, which stop in Halt mode
        // while the chip's go on.
        let now = self.cpu.now();
        let cycle =
            shared.domains.master.map_or(now, |master| chip.domains().cycle_at(master, now));
        let divider = shared.cpu_clock.divider_at(cycle);
        self.cpu.divider_set(divider);
        let before = self.cpu.registers();
        self.from_ram = mem.is_ram(before.pc);
        let (busy, from_ram) = (self.busy(chip), self.from_ram);
        let step = self.cpu.step(&mut ChipBus { mem, busy, from_ram })?;
        self.ran(step, before, mem, chip)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        let answer = match self.waiting.take().expect("the core waits for the chip") {
            Waiting::Entered => return answer.map(|_| CoreStep::Running),
            Waiting::Halted => return answer.map(|_| CoreStep::Idle(1)),
            Waiting::Woken(irq) => {
                answer?;
                self.waiting = Some(Waiting::Entered);
                return Ok(CoreStep::Waiting(self.cpu.now(), Request::Acknowledge(irq)));
            }
            Waiting::Cpu => answer.map(|value| value as u8),
            Waiting::Unwritten(addr) => {
                Ok(mem.find(addr).map(|(r, offset)| r.bytes[offset]).unwrap())
            }
        };
        // A step that waited touched a peripheral or reported, so it is
        // never a loop that changes nothing. HALT does not wait.
        let (busy, from_ram) = (self.busy(chip), self.from_ram);
        let step = self.cpu.resume(&mut ChipBus { mem, busy, from_ram }, answer)?;
        self.step(step, mem)
    }

    /// With the priorities that the last step took: only an access
    /// changes them, and an access by the core ends its idling. In Halt
    /// or Active-halt mode, a request that wakes the chip is work, for the
    /// core to start waking, and so is the end of its wakeup.
    fn has_work(&mut self, lines: &Lines) -> bool {
        let lines = lines.low();
        match self.halted {
            Some(Halted::Asleep(mode)) => lines & self.wake(mode) != 0,
            Some(Halted::Waking(_, at)) => self.cpu.now() >= at,
            None => self.would_take(lines),
        }
    }

    /// The end of a wakeup from Halt mode.
    fn next_event(&self) -> Option<u64> {
        match self.halted {
            Some(Halted::Waking(_, at)) => Some(at),
            Some(Halted::Asleep(_)) | None => None,
        }
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cpu.skip_until(cycle);
    }
}

#[cfg(test)]
mod tests;

/// The interrupt request lines of `device` that wake the chip from the
/// sleep mode its description names `mode`, one bit each.
pub(crate) fn wake_lines(device: &Description, mode: &str) -> u64 {
    let interrupts = device.peripherals.iter().flat_map(|peripheral| &peripheral.interrupts);
    let waking = interrupts.filter(|interrupt| interrupt.wakeup.iter().any(|m| m == mode));
    waking.fold(0, |lines, interrupt| lines | 1 << interrupt.number)
}

/// The chip's interrupt request lines as the interrupt controller takes
/// them, one bit an IRQ.
///
/// RM0016 rev 14 section 6.1: "Up to 32 interrupt vectors fixed by
/// hardware", of which IRQ n has vector n + 2. A chip whose peripherals
/// request a line past 31 is built wrong.
fn itc_lines(lines: u64) -> u32 {
    u32::try_from(lines).expect("the STM8's interrupt controller has no IRQ past 31")
}
