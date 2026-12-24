//! A board with a W65C02S: the core, RAM and ROM, and peripherals at
//! addresses that the board decodes, built from a description.
//!
//! The board's description is a chip file of the family in `boards/sbc`,
//! with `[core.w65c02s]`. Its memories named `ram` and `rom`, and those
//! whose names start so, are RAM and ROM. Its peripherals are on the bus at
//! their blocks, and a peripheral with `repeat` answers at each copy of its
//! registers. An address that nothing decodes faults when it is read or
//! written, as does a write to ROM.
//!
//! The board's pins are named for what they belong to: `VIA.PB0` is PB0 of
//! the peripheral VIA. The core's IRQB and NMIB are pins of the board. A
//! W65C22's IRQB reaches the core's through a diode, so that the line can
//! be shared, as the W65C22 datasheet of 2010-09-13 suggests in section
//! 3.5.
//!
//! A W65C51N's IRQB is an open drain output, on the core's IRQB directly.
//! The board ties its CTSB, DSRB and DCDB low and pulls its RxD up, so
//! that it sends, its modem lines read as ready, and its receiver sees an
//! idle line until something drives RxD. Its RxC is not connected. The
//! `clock` of its description is the crystal that the board has between its
//! XTLI and XTLO. Without one, the two pins are left for a crystal of the
//! simulation, or XTLI for a clock. The W65C51N looks for either as the
//! simulation starts, and the board does not run without.
//!
//! The board pulls the core's IRQB and NMIB up, as the W65C02S datasheet of
//! 2022-04-08 asks of inputs that nothing drives (table 7-1, "Unused input-only
//! pins ... Must be tied to VDD"), so that a device on the board's net only has
//! to pull it low.

use std::collections::BTreeMap;

use microsim_core::chip::{
    BuildError, Chip, Core, Io, IoAccess, Machine, Memory as CoreMemory, NoSuchPad, Request,
    Step as CoreStep, Wiring, oscillator,
};
use microsim_core::finding::{ComponentId, Finding, FindingKind};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{AddressMap, BusCx, MemoryMapped, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{Crystal, Drive, Electrical, Element, Level, NetId, Nets};
use microsim_core::sim::{Builder, Time, join};
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{ComponentFault, Lines, PeripheralFault};
use microsim_desc::Chip as Description;
use microsim_loader::{LoadError, Segment};

use crate::cpu::{Access, Answer, Bus, Cpu, Inputs, Step};
use crate::{w65c22, w65c51n};

/// The electrical characteristics of the board's pull resistors, whose values
/// its description does not give.
const PULLS: Electrical = Electrical::PLACEHOLDER;

/// What the core reports itself as, in findings.
const BY: &str = "a W65C02S";

/// The interrupt lines, as the chip's interrupt requests number them.
const IRQ_LINE: u64 = 1 << 0;
const NMI_LINE: u64 = 1 << 1;

/// A board with a W65C02S.
pub type Board = Machine<Processor>;

/// What it takes to build a board.
#[derive(Clone, Debug)]
pub struct Config {
    pub description: Description,
    /// The frequency of PHI2.
    pub hz: u64,
}

impl Config {
    /// The board `description`, clocked at `hz`.
    pub fn new(description: Description, hz: u64) -> Config {
        Config { description, hz }
    }
}

/// The W65C02S as a core of a [`Machine`].
#[derive(Clone, Debug, Default)]
pub struct Processor {
    pub cpu: Cpu,
    /// What the step in progress waits for the chip to do.
    waiting: Option<Waiting>,
}

/// What a step of the core waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Waiting {
    /// The core does, with the answer.
    Cpu,
    /// The finding of a reserved opcode: the step is over after it.
    Report,
    /// The finding of a read of RAM at the address that nothing has
    /// written: the core carries on with what the RAM holds.
    Unwritten(u16),
}

/// What a byte of the address space is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Decode {
    /// Nothing: a peripheral, or nothing at all.
    Io,
    Ram,
    Rom,
}

/// 64 KiB of `value`, made on the heap.
///
/// `Box::new([value; 0x10000])` would build the array on the stack first.
fn filled<T: Clone>(value: T) -> Box<[T; 0x10000]> {
    let Ok(array) = vec![value; 0x10000].into_boxed_slice().try_into() else {
        unreachable!("a vector of 0x10000 elements has 0x10000 elements")
    };
    array
}

/// The RAM and ROM of a board, and which bytes of RAM hold a known value.
///
/// SRAM holds no known value at power-on. A byte of RAM is written by the
/// image, by firmware or by a debugger, and a read of one that is not is a
/// finding where the core uses the value.
#[derive(Clone)]
pub struct Memory {
    bytes: Box<[u8; 0x10000]>,
    decode: Box<[Decode; 0x10000]>,
    written: Box<[bool; 0x10000]>,
}

impl Memory {
    /// The board's memories, from its description, all 0 and none of the
    /// RAM written.
    fn new(description: &Description) -> Result<Memory, String> {
        let mut decode = filled(Decode::Io);
        for memory in &description.memories {
            let kind = if memory.name.starts_with("ram") {
                Decode::Ram
            } else if memory.name.starts_with("rom") {
                Decode::Rom
            } else {
                return Err(format!("memory {} is neither RAM nor ROM", memory.name));
            };
            let size = memory.size.ok_or_else(|| format!("memory {} has no size", memory.name))?;
            let end = u64::from(memory.start) + u64::from(size);
            if end > 0x10000 {
                return Err(format!("memory {} is past 64 KiB", memory.name));
            }
            for byte in &mut decode[memory.start as usize..end as usize] {
                if *byte != Decode::Io {
                    return Err(format!("memory {} overlaps another", memory.name));
                }
                *byte = kind;
            }
        }
        Ok(Memory { bytes: filled(0), decode, written: filled(false) })
    }

    /// Read without side effects, for tests and debuggers. `None` where
    /// there is no memory.
    pub fn peek(&self, addr: u16) -> Option<u8> {
        (self.decode[usize::from(addr)] != Decode::Io).then(|| self.bytes[usize::from(addr)])
    }

    /// The bytes of `size` at `addr`, if all of them are memory.
    fn span(&self, addr: u32, size: Size) -> Option<std::ops::Range<usize>> {
        let end = addr.checked_add(size.bytes())?;
        let span = addr as usize..end as usize;
        (end <= 0x10000 && self.decode[span.clone()].iter().all(|&kind| kind != Decode::Io))
            .then_some(span)
    }
}

impl CoreMemory for Memory {
    /// Put the segments into RAM or ROM. A segment that falls on anything
    /// else does not fit.
    fn load(&mut self, segments: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        for segment in segments {
            let out = LoadError::OutOfRange { addr: segment.addr, len: segment.data.len() };
            let size = u32::try_from(segment.data.len()).map_err(|_| out.clone())?;
            let end = segment.addr.checked_add(size).ok_or(out.clone())?;
            let span = segment.addr as usize..end as usize;
            if end > 0x10000 || self.decode[span.clone()].contains(&Decode::Io) {
                return Err(out);
            }
            self.bytes[span.clone()].copy_from_slice(&segment.data);
            self.written[span].fill(true);
        }
        Ok(())
    }

    /// Nothing has written the RAM.
    fn power_off(&mut self) {
        for (index, decode) in self.decode.iter().enumerate() {
            if *decode == Decode::Ram {
                (self.bytes[index], self.written[index]) = (0, false);
            }
        }
    }

    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        let span = self.span(addr, size)?;
        Some(self.bytes[span].iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    /// A debugger writes ROM too, as a programmer would.
    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        let span = self.span(addr, size)?;
        for (index, byte) in self.bytes[span.clone()].iter_mut().enumerate() {
            *byte = (value >> (8 * index)) as u8;
        }
        self.written[span].fill(true);
        Some(Ok(()))
    }
}

/// The core's bus on the board: memory answers at once, and the rest is
/// left to the chip.
struct BoardBus<'a> {
    mem: &'a mut Memory,
    io: &'a Io,
}

impl Bus for BoardBus<'_> {
    /// A read of RAM that nothing has written is left to the chip too, as
    /// [`Processor::step`] reports it.
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        let index = usize::from(addr);
        Ok(match self.mem.decode[index] {
            Decode::Ram if !self.mem.written[index] => Answer::Io,
            Decode::Io => Answer::Io,
            Decode::Ram | Decode::Rom => Answer::Now(self.mem.bytes[index]),
        })
    }

    /// The value of a cycle that the core throws away does not matter,
    /// whether or not the RAM was written.
    fn discard(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        Ok(match self.mem.decode[usize::from(addr)] {
            Decode::Io => Answer::Io,
            Decode::Ram | Decode::Rom => Answer::Now(self.mem.bytes[usize::from(addr)]),
        })
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        match self.mem.decode[usize::from(addr)] {
            Decode::Io => Ok(Answer::Io),
            Decode::Ram => {
                self.mem.bytes[usize::from(addr)] = value;
                self.mem.written[usize::from(addr)] = true;
                Ok(Answer::Now(()))
            }
            Decode::Rom => Err(ComponentFault::ReadOnly { addr: u32::from(addr) }),
        }
    }

    /// The pins as they are during `cycle`, with what changed at its
    /// start: the lines requested from the cycle after, as a peripheral's
    /// request counts from the cycle after its change. The chip has caught
    /// up to the core, so it knows them.
    fn inputs(&mut self, cycle: u64) -> Inputs {
        inputs(self.io.interrupts(cycle + 1).low())
    }
}

/// The interrupt inputs that the interrupt lines `lines` assert.
fn inputs(lines: u64) -> Inputs {
    Inputs { irq: lines & IRQ_LINE != 0, nmi: lines & NMI_LINE != 0 }
}

impl Processor {
    /// What a step of the core comes to for the chip. A step that waits
    /// to read RAM waits for the finding of a read of RAM that nothing has
    /// written.
    fn step(&mut self, step: Step, mem: &Memory) -> CoreStep {
        match step {
            Step::Ran(_) => CoreStep::Running,
            Step::Reserved { .. } => {
                self.waiting = Some(Waiting::Report);
                let report = Request::Report(FindingKind::ReservedOpcode, BY);
                CoreStep::Waiting(self.cpu.now(), report)
            }
            Step::Waiting { cycle, access: Access::Read(addr) }
                if mem.decode[usize::from(addr)] == Decode::Ram =>
            {
                self.waiting = Some(Waiting::Unwritten(addr));
                let report = Request::Report(FindingKind::UnwrittenMemory, BY);
                CoreStep::Waiting(cycle, report)
            }
            Step::Waiting { cycle, access } => {
                self.waiting = Some(Waiting::Cpu);
                let request = match access {
                    Access::Read(addr) => IoAccess::Read(addr.into(), Size::Byte),
                    Access::Write(addr, value) => {
                        IoAccess::Write(addr.into(), Size::Byte, value.into())
                    }
                };
                let request = Request::Access(request);
                CoreStep::Waiting(cycle, request)
            }
            Step::Idle => CoreStep::Idle(1),
        }
    }

    /// What a step that did not wait for the chip comes to. One that
    /// jumped to itself without touching the stack changes nothing, as it
    /// touched only memory: its repetitions can be skipped, in whole
    /// repetitions, until an interrupt.
    fn ran(&mut self, step: Step, before: crate::Registers, mem: &Memory) -> CoreStep {
        let after = self.cpu.registers();
        match step {
            Step::Ran(cycles) if after.pc == before.pc && after.s == before.s => {
                CoreStep::Idle(cycles.into())
            }
            _ => self.step(step, mem),
        }
    }
}

/// A W65C51N's pins, each on the net `pin` gives it, with the board's ties and
/// pull-up on CTSB, DSRB, DCDB and RxD.
fn acia_pins(
    name: &str,
    pin: &mut dyn FnMut(String, &mut Nets) -> NetId,
    nets: &mut Nets,
    component: ComponentId,
    now: Time,
    irqb: NetId,
) -> w65c51n::Pins {
    let mut signal = |signal: &str| pin(format!("{name}.{signal}"), nets);
    let acia_pins = w65c51n::Pins {
        txd: signal("TxD"),
        rxd: signal("RxD"),
        rxc: signal("RxC"),
        rtsb: signal("RTSB"),
        ctsb: signal("CTSB"),
        dtrb: signal("DTRB"),
        dsrb: signal("DSRB"),
        dcdb: signal("DCDB"),
        irqb,
    };
    let pulls = [
        (acia_pins.ctsb, Drive::PullDown),
        (acia_pins.dsrb, Drive::PullDown),
        (acia_pins.dcdb, Drive::PullDown),
        (acia_pins.rxd, Drive::PullUp),
    ];
    for (net, pull) in pulls {
        let driver = nets.add_driver(net, component, PULLS);
        nets.drive(driver, pull, now);
    }
    acia_pins
}

/// What a W65C51N runs its baud rate generator from.
struct Oscillator {
    /// The name of the W65C51N, and which peripheral it is.
    name: String,
    id: PeripheralId,
    /// The nets of XTLI and XTLO.
    xtl: [NetId; 2],
    /// The frequency in hertz of the board's crystal between them, if it has
    /// one.
    hz: Option<u64>,
}

impl Oscillator {
    /// Place the board's crystal, with the capacitor of 30 pF at XTLI that the
    /// W65C51N datasheet of 2024-03-18 has in figure 4a, and have the W65C51N
    /// run from what is between its pins as the chip starts.
    fn add(self, sim: &mut Builder, chip: &mut Chip) {
        let Oscillator { name, id, xtl: ends, hz } = self;
        let rails = sim.rails(sim.component()).expect("a board is built on its rails");
        if let Some(hz) = hz {
            let crystal = Crystal::new(Frequency::from_hz(hz));
            let reference = format!("{name}'s crystal");
            let mut part = sim.build_component(reference, None);
            part.add_element(Element::Crystal { ends, crystal });
            let capacitance = Capacitance::from_pf(30);
            part.add_element(Element::Capacitor { ends: [ends[0], rails.gnd], capacitance });
        }
        let pins = oscillator::Pins { input: ends[0], output: ends[1], ground: rails.gnd };
        // Without thresholds, as the board's supply is not modelled: it reads
        // the net's level, as the board's other inputs do.
        let now = sim.now();
        let xtli = sim.nets_mut().add_input(ends[0], rails, Vec::new(), now);
        let domain = chip.add_board_oscillator(move |cx| {
            w65c51n::find_clock(cx, id, pins, xtli)
                .map_err(|fault| ComponentFault::Peripheral { peripheral: name.clone(), fault })
        });
        chip.place(id, domain);
    }
}

impl Core for Processor {
    type Memory = Memory;
    type Config = Config;

    /// A board as its description gives it, every entry of which is
    /// checked.
    fn build(sim: &mut Builder, config: Config, wiring: Wiring) -> Result<Board, BuildError> {
        let Config { description, hz } = config;
        let mut board = wiring.pads;
        let name = description.name.clone();
        let refuse = |why: String| BuildError::Config { chip: name.clone(), why };
        if !matches!(description.core, microsim_desc::Core::W65c02s(_)) {
            return Err(refuse("its core is not a W65C02S".to_owned()));
        }
        if let Some(entry) = description.unchecked().into_iter().next() {
            return Err(refuse(format!("its {entry} is not checked")));
        }
        let memory = Memory::new(&description).map_err(refuse)?;

        let now = sim.now();
        let component = sim.component();
        let nets = sim.nets_mut();
        let mut pins = BTreeMap::new();
        let mut pin = |name: String, nets: &mut Nets| {
            let net = board.remove(&name).unwrap_or_else(|| nets.add(&name));
            pins.insert(name, net);
            net
        };
        let (irqb, nmib) = (pin("IRQB".to_owned(), nets), pin("NMIB".to_owned(), nets));
        for net in [irqb, nmib] {
            let pull_up = nets.add_driver(net, component, PULLS);
            nets.drive(pull_up, Drive::PullUp, now);
        }

        let mut peripherals = Peripherals::new();
        let mut map = AddressMap::new();
        let mut acias = Vec::new();
        peripherals.push("W65C02S", interrupt_pins(irqb, nmib));
        for peripheral in &description.peripherals {
            let name = &peripheral.name;
            let (Some(base), Some(size)) = (peripheral.base, peripheral.size) else {
                return Err(refuse(format!("{name} has no block")));
            };
            if u64::from(base) + u64::from(size) > 0x10000 {
                return Err(refuse(format!("{name} is past 64 KiB")));
            }
            if (base..base + size).any(|addr| memory.decode[addr as usize] != Decode::Io) {
                return Err(refuse(format!("{name} overlaps memory")));
            }
            let id = match &peripheral.kind[..] {
                "w65c22" => {
                    let mut signal = |signal: &str| pin(format!("{name}.{signal}"), nets);
                    let via_pins = w65c22::Pins {
                        pa: std::array::from_fn(|bit| signal(&format!("PA{bit}"))),
                        pb: std::array::from_fn(|bit| signal(&format!("PB{bit}"))),
                        control: ["CA1", "CA2", "CB1", "CB2"].map(&mut signal),
                        irqb,
                    };
                    let via = w65c22::new(peripheral, via_pins, nets, component).map_err(refuse)?;
                    peripherals.push(name, via)
                }
                "w65c51n" => {
                    let acia_pins = acia_pins(name, &mut pin, nets, component, now, irqb);
                    let acia =
                        w65c51n::new(peripheral, acia_pins, nets, component).map_err(refuse)?;
                    let id = peripherals.push(name, acia);
                    let xtl = ["XTLI", "XTLO"].map(|end| pin(format!("{name}.{end}"), nets));
                    acias.push(Oscillator { name: name.clone(), id, xtl, hz: peripheral.clock });
                    id
                }
                kind => return Err(refuse(format!("{name} is a {kind}, which has no model"))),
            };
            map.claim(base, base + size - 1, id);
        }
        if let Some(pin) = board.keys().next() {
            return Err(BuildError::NoSuchPad(NoSuchPad {
                chip: description.name.clone(),
                pad: pin.clone(),
                pads: pins.keys().cloned().collect(),
            }));
        }

        let mut chip = Chip::new(Io::new(peripherals, map), hz);
        for acia in acias {
            acia.add(sim, &mut chip);
        }
        Ok(Machine::new(name, Processor::default(), memory, chip, pins))
    }

    fn now(&self) -> u64 {
        self.cpu.now()
    }

    fn reset(&mut self, _: &mut Memory) {
        self.waiting = None;
        self.cpu.reset();
    }

    fn power_on(&mut self, _: &mut Memory) {
        self.waiting = None;
        self.cpu.power_on();
    }

    fn advance(
        &mut self,
        _: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        let io = &chip.io;
        let before = self.cpu.registers();
        let step = self.cpu.step(&mut BoardBus { mem, io })?;
        Ok(self.ran(step, before, mem))
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<CoreStep, ComponentFault> {
        let io = &chip.io;
        match self.waiting.take().expect("the core waits for the chip") {
            Waiting::Report => Ok(CoreStep::Running),
            Waiting::Cpu => {
                let answer = answer.map(|value| value as u8);
                // A step that waited touched a peripheral, so it is never a
                // loop that changes nothing.
                let step = self.cpu.resume(&mut BoardBus { mem, io }, answer)?;
                Ok(self.step(step, mem))
            }
            Waiting::Unwritten(addr) => {
                let value = mem.bytes[usize::from(addr)];
                let step = self.cpu.resume(&mut BoardBus { mem, io }, Ok(value))?;
                Ok(self.step(step, mem))
            }
        }
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        self.cpu.is_woken_by(inputs(lines.low()))
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cpu.skip_until(cycle);
    }
}

/// The core's IRQB and NMIB, as interrupt lines: each is requested while
/// its pin is low.
fn interrupt_pins(irqb: NetId, nmib: NetId) -> Async<PinLines> {
    Async::new(PinLines::default(), move |cx| async move {
        join(follow(&cx, irqb, IRQ_LINE), follow(&cx, nmib, NMI_LINE)).await;
    })
}

/// Request `line` while `net` is low. A level that is neither high nor low
/// is a finding, and does not assert the input.
// TODO: the datasheet of 2022-04-08 gives no set-up time for IRQB and NMIB
// before the core samples them. This takes a change at the start of a cycle
// as in time for a sample in that cycle.
async fn follow(cx: &Cx<PinLines>, net: NetId, line: u64) {
    loop {
        let level = cx.level(net);
        let time = cx.nets(|_, clock| clock.time_of_edge(cx.now()));
        if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
            cx.report(finding);
        }
        let asserted = level == Level::Low;
        let cycle = cx.now();
        cx.regs(|lines| lines.set(cycle, line, asserted));
        cx.changed(net).await;
    }
}

/// The interrupt lines that the core's pins request.
#[derive(Clone, Debug, Default)]
struct PinLines {
    /// The lines requested after the last change.
    lines: u64,
    /// The cycle of the last change, and the lines before it.
    changed: u64,
    before: u64,
}

impl PinLines {
    /// Request `line`, or not, from the cycle after `cycle`.
    fn set(&mut self, cycle: u64, line: u64, on: bool) {
        self.before = self.interrupts(cycle);
        self.changed = cycle;
        self.lines = if on { self.lines | line } else { self.lines & !line };
    }
}

impl MemoryMapped for PinLines {
    /// It has no registers, and so no addresses.
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::BadDataAddress { addr })
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::BadDataAddress { addr })
    }
}

impl Registers for PinLines {
    fn interrupts(&self, cycle: u64) -> u64 {
        if cycle > self.changed { self.lines } else { self.before }
    }
}

#[cfg(test)]
mod tests;
