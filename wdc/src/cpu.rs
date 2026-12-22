//! The W65C02S core: its registers, the bus it runs on, and how it steps.
//!
//! # Every cycle is a bus cycle
//!
//! The W65C02S reads or writes memory in every cycle, including the cycles
//! in which it only works inside: it then reads an address it does not
//! need, a dummy read. A read can have side effects on I/O, such as
//! clearing a flag, so the core does every one, at its address.
//!
//! # Waiting for the bus mid-instruction
//!
//! A [`Bus`] can leave a cycle to whoever runs the core, as for the
//! register of a peripheral that has to catch up first. The core then
//! returns [`Step::Waiting`] with the access and its cycle, and
//! [`Cpu::resume`] carries on with the answer.
//!
//! To carry on, the core replays: it goes back to the registers as they
//! were when the instruction started, and runs the instruction again from
//! its start. The cycles before the one that waited are not done again:
//! each takes what it came to the first time, which the core keeps for
//! the instruction in progress. Instructions are then plain code that does
//! one access per cycle, and only the instruction that waits pays for it.
//!
//! # Sampling the interrupt inputs
//!
//! The core samples IRQB and NMIB in the last cycle of an operation, for
//! what comes after it. It asks the bus for that sample at the start of the
//! next step, when whoever runs the core has caught up to the cycle.
//!
//! # Undefined registers
//!
//! After reset, the datasheet leaves A, X, Y, S and the N, V, Z and C flags
//! to the firmware (W65C02S datasheet of 2022-04-08, section 3.11: "All
//! Registers are initialized by software except the Decimal and Interrupt
//! disable mode select bits"). Using one before the firmware set it is a
//! [`ComponentFault::Undefined`].
//!
//! The flags are copied onto the stack by PHP, BRK and the interrupts. An
//! undefined flag is copied as 0, and is defined after PLP or RTI pulls it
//! back.
// TODO: carry undefined flags through the stack, so that one pulled back
// is still undefined.

use microsim_core::ComponentFault;

/// The vectors. W65C02S datasheet of 2022-04-08, table 3-1.
pub const NMI_VECTOR: u16 = 0xFFFA;
pub const RESET_VECTOR: u16 = 0xFFFC;
pub const IRQ_VECTOR: u16 = 0xFFFE;

/// The bits of the processor status register P. W65C02S datasheet of
/// 2022-04-08, figure 2-2.
pub mod flag {
    pub const N: u8 = 0x80;
    pub const V: u8 = 0x40;
    /// Always 1.
    pub const ONE: u8 = 0x20;
    /// 1 when P is pushed by BRK or PHP, 0 when pushed by an interrupt.
    /// It is not a bit of P itself, which reads it as 1.
    pub const B: u8 = 0x10;
    pub const D: u8 = 0x08;
    pub const I: u8 = 0x04;
    pub const Z: u8 = 0x02;
    pub const C: u8 = 0x01;
}

/// The memory and I/O around the core, which it reads or writes once in
/// every cycle.
pub trait Bus {
    /// Read `addr`.
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault>;

    /// Read `addr` in a cycle whose data the core throws away. The access
    /// is the same on the bus, but its value does not matter.
    fn discard(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        self.read(addr)
    }

    /// Write `value` to `addr`.
    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault>;

    /// The interrupt inputs as they were at `cycle`, counted as
    /// [`Cpu::now`] counts. The core asks for the cycle it is at, or for an
    /// earlier one.
    fn inputs(&mut self, cycle: u64) -> Inputs;
}

/// How a [`Bus`] answers an access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer<T> {
    /// Done, with this result.
    Now(T),
    /// Not done: whoever runs the core does it, and hands the core the
    /// result with [`Cpu::resume`]. Nothing has happened yet.
    Io,
}

/// The interrupt inputs, as levels: true where the pin is low, which
/// asserts it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Inputs {
    /// IRQB. Level-sensitive. W65C02S datasheet of 2022-04-08, section 3.4.
    pub irq: bool,
    /// NMIB. A falling edge requests the interrupt. W65C02S datasheet of
    /// 2022-04-08, section 3.6.
    pub nmi: bool,
}

/// A bus cycle that the core leaves to whoever runs it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    Read(u16),
    Write(u16, u8),
}

/// What a step of the core came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// An instruction, the entry to an interrupt or the reset sequence
    /// took this many cycles.
    Ran(u32),
    /// The instruction at `pc` was the reserved opcode `opcode`, which the
    /// core ran as the NOP the datasheet makes it, in `cycles` cycles.
    /// Firmware that runs one is almost certainly broken.
    Reserved { opcode: u8, pc: u16, cycles: u32 },
    /// The step waits for `access`, at `cycle`. [`Cpu::resume`] carries on
    /// with its result.
    Waiting { cycle: u64, access: Access },
    /// The core is stopped by STP, or waits for an interrupt after WAI.
    /// Nothing changes until an input does, or a reset: let time pass
    /// with [`Cpu::skip_until`].
    Idle,
}

/// The registers, as a debugger or a test sees them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Registers {
    pub a: u8,
    pub x: u8,
    pub y: u8,
    pub s: u8,
    /// P, with the bits that are always 1 set.
    pub p: u8,
    pub pc: u16,
}

/// What the core is doing between steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Mode {
    /// RESB went high: the reset sequence is next.
    Reset,
    Run,
    /// WAI: waiting for an interrupt.
    Wait,
    /// STP: stopped until a reset.
    Stop,
}

/// Which of the registers and flags the firmware has set, as bits: the
/// flags' own bits of P, and these for the registers.
pub(crate) mod known {
    pub const A: u16 = 0x100;
    pub const X: u16 = 0x200;
    pub const Y: u16 = 0x400;
    pub const S: u16 = 0x800;
    pub const FLAGS: u16 = 0xC3;
}

/// Everything an instruction may change in the core, to go back to when
/// it waits.
#[derive(Clone, Copy, Debug)]
pub(crate) struct State {
    pub a: u8,
    pub x: u8,
    pub y: u8,
    pub s: u8,
    /// P, without the bits that are always 1.
    pub p: u8,
    pub pc: u16,
    /// What of the above is defined: see [`known`].
    pub known: u16,
    pub mode: Mode,
    /// NMIB was asserted when last sampled.
    pub nmi_level: bool,
    /// A falling edge of NMIB requests an interrupt.
    pub nmi: bool,
    /// IRQB was asserted, with I clear, when last sampled.
    pub irq: bool,
    /// The inputs are to be sampled as they were in the last cycle of the
    /// operation before, with I as it was then.
    pub poll: Option<bool>,
}

/// Why an instruction stopped before its end.
pub(crate) enum Stop {
    /// It waits for whoever runs the core to do this access.
    Io(Access),
    Fault(ComponentFault),
}

impl From<ComponentFault> for Stop {
    fn from(fault: ComponentFault) -> Stop {
        Stop::Fault(fault)
    }
}

/// How an operation that ran to its end went.
pub(crate) enum Done {
    Ran,
    /// A reserved opcode, run as a NOP.
    Reserved(u8),
    /// Asleep, without a bus cycle.
    Idle,
}

/// The W65C02S core.
#[derive(Clone, Debug)]
pub struct Cpu {
    pub(crate) st: State,
    /// The state as the operation in progress started.
    start: State,
    /// Cycles since power-on. Reset keeps counting.
    now: u64,
    /// What each bus cycle of the operation in progress came to: the value
    /// read, or 0 for a write. A replay takes them from here.
    journal: Vec<u8>,
    /// The bus cycle of the operation in progress that is next.
    cycle: usize,
    /// A step waits for [`Cpu::resume`].
    waiting: bool,
    /// For CLI, SEI and PLP: I as it was before the instruction, which is
    /// what the interrupt poll sees.
    pub(crate) poll_i: Option<bool>,
}

impl Default for Cpu {
    fn default() -> Self {
        Cpu::new()
    }
}

impl Cpu {
    /// A core as at power-on, with RESB just released: the first step is
    /// the reset sequence. Every register is undefined.
    pub fn new() -> Cpu {
        let st = State {
            a: 0,
            x: 0,
            y: 0,
            s: 0,
            p: 0,
            pc: 0,
            known: 0,
            mode: Mode::Reset,
            nmi_level: false,
            nmi: false,
            irq: false,
            poll: None,
        };
        Cpu { st, start: st, now: 0, journal: Vec::new(), cycle: 0, waiting: false, poll_i: None }
    }

    /// A running core with these registers, all of them defined, about to
    /// execute the instruction at `pc`.
    pub fn with_registers(registers: Registers) -> Cpu {
        let mut cpu = Cpu::new();
        let Registers { a, x, y, s, p, pc } = registers;
        cpu.st = State {
            a,
            x,
            y,
            s,
            p: p & !(flag::ONE | flag::B),
            pc,
            known: known::A | known::X | known::Y | known::S | known::FLAGS,
            mode: Mode::Run,
            ..cpu.st
        };
        cpu
    }

    /// The registers. Undefined ones read as whatever they hold.
    pub fn registers(&self) -> Registers {
        let st = &self.st;
        Registers { a: st.a, x: st.x, y: st.y, s: st.s, p: st.p | flag::ONE | flag::B, pc: st.pc }
    }

    /// Cycles since power-on.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// Whether WAI or STP has stopped the core.
    pub fn is_asleep(&self) -> bool {
        matches!(self.st.mode, Mode::Wait | Mode::Stop)
    }

    /// Whether `inputs` would give a core that is idle something to do: one
    /// asleep in WAI, or one going round a loop that changes nothing. STP
    /// waits for a reset alone.
    pub fn is_woken_by(&self, inputs: Inputs) -> bool {
        let nmi = inputs.nmi && !self.st.nmi_level;
        match self.st.mode {
            Mode::Stop => false,
            Mode::Wait => nmi || inputs.irq,
            Mode::Run => nmi || (inputs.irq && !self.has(flag::I)),
            Mode::Reset => true,
        }
    }

    /// RESB went low and back high: the next step is the reset sequence.
    pub fn reset(&mut self) {
        assert!(!self.waiting, "a reset in the middle of a step");
        self.st.mode = Mode::Reset;
    }

    /// Start as at power-on, with every register undefined. The cycles go on
    /// counting.
    pub fn power_on(&mut self) {
        *self = Cpu { now: self.now, ..Cpu::new() };
    }

    /// Let time pass to `cycle` while the core is idle.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
    }

    /// Do the next thing: the reset sequence, the entry to an interrupt,
    /// or one instruction.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        assert!(!self.waiting, "a step while another waits for its access");
        self.journal.clear();
        self.sample(bus);
        self.start = self.st;
        self.run(bus)
    }

    /// Carry on with the step that waits, now that its access came to
    /// `answer`: the value read, or anything for a write.
    pub fn resume<B: Bus>(
        &mut self,
        bus: &mut B,
        answer: Result<u8, ComponentFault>,
    ) -> Result<Step, ComponentFault> {
        assert!(self.waiting, "a resume without a step that waits");
        self.waiting = false;
        self.journal.push(answer?);
        self.run(bus)
    }

    /// Run the operation in progress from its start, replaying what is
    /// in the journal.
    fn run<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        self.st = self.start;
        self.cycle = 0;
        self.poll_i = None;
        let pc = self.st.pc;
        match self.operate(bus) {
            Ok(Done::Idle) => Ok(Step::Idle),
            Ok(done) => {
                let cycles = self.cycle as u32;
                self.st.poll = Some(self.poll_i.unwrap_or(self.has(flag::I)));
                self.now += u64::from(cycles);
                Ok(match done {
                    Done::Reserved(opcode) => Step::Reserved { opcode, pc, cycles },
                    _ => Step::Ran(cycles),
                })
            }
            Err(Stop::Io(access)) => {
                self.st = self.start;
                self.waiting = true;
                Ok(Step::Waiting { cycle: self.now + self.cycle as u64, access })
            }
            Err(Stop::Fault(fault)) => Err(fault),
        }
    }

    /// Sample the interrupt inputs, before the operation in progress
    /// starts: as they were in the last cycle of the operation before, and
    /// in WAI as they are.
    ///
    /// The datasheet of 2022-04-08 does not say in which cycle the core
    /// samples them. The last cycle of an operation is when the NMOS 6502
    /// does, as analyses of its circuit found: an interrupt asserted before
    /// the last cycle of an instruction is taken after it. CLI, SEI and PLP
    /// change I in their last cycle, too late for the sample, which sees I
    /// as it was.
    // TODO: check on a W65C02S in which cycle it samples IRQB and NMIB.
    fn sample<B: Bus>(&mut self, bus: &mut B) {
        if let Some(i) = self.st.poll.take() {
            let inputs = bus.inputs(self.now - 1);
            self.sample_nmi(inputs);
            self.st.irq = inputs.irq && !i;
        }
        if self.st.mode == Mode::Wait && !self.st.nmi && !self.st.irq {
            let inputs = bus.inputs(self.now);
            self.sample_nmi(inputs);
            // With I set, IRQB ends WAI without the interrupt: the core
            // goes on with the next instruction.
            // TODO: the datasheet of 2022-04-08 does not say what WAI does
            // with I set. This follows WDC's other documents and common
            // use, and needs a test on hardware.
            if inputs.irq {
                self.st.irq = !self.has(flag::I);
                self.st.mode = Mode::Run;
            }
        }
    }

    /// The reset sequence, an interrupt's entry, or the next instruction.
    fn operate<B: Bus>(&mut self, bus: &mut B) -> Result<Done, Stop> {
        match self.st.mode {
            Mode::Reset => return self.reset_sequence(bus).map(|()| Done::Ran),
            Mode::Stop => return Ok(Done::Idle),
            Mode::Wait if !self.st.nmi && !self.st.irq => return Ok(Done::Idle),
            Mode::Wait | Mode::Run => self.st.mode = Mode::Run,
        }
        if std::mem::take(&mut self.st.nmi) {
            self.st.irq = false;
            self.interrupt(bus, NMI_VECTOR, false)?;
            return Ok(Done::Ran);
        }
        if std::mem::take(&mut self.st.irq) {
            self.interrupt(bus, IRQ_VECTOR, false)?;
            return Ok(Done::Ran);
        }
        self.execute(bus)
    }

    /// Take a falling edge of NMIB.
    // TODO: an NMIB pulse that starts and ends between two samples is
    // missed. The chip latches the edge whenever it comes.
    fn sample_nmi(&mut self, inputs: Inputs) {
        if inputs.nmi && !self.st.nmi_level {
            self.st.nmi = true;
        }
        self.st.nmi_level = inputs.nmi;
    }

    /// The seven cycles after RESB goes high. W65C02S datasheet of
    /// 2022-04-08, section 3.11.
    ///
    /// The datasheet gives the length of the sequence and that it ends by
    /// reading the vector. The cycles before are as on the NMOS 6502, from
    /// analyses of its circuit: two reads at the PC, and three at the stack
    /// as if pushing, with S counting down. S is undefined, so which
    /// addresses of the stack's page these read is as well.
    // TODO: check the bus cycles of the reset sequence on a W65C02S.
    fn reset_sequence<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        let pc = self.st.pc;
        self.discard(bus, pc)?;
        self.discard(bus, pc)?;
        for _ in 0..3 {
            self.discard(bus, 0x100 | u16::from(self.st.s))?;
            self.st.s = self.st.s.wrapping_sub(1);
        }
        self.st.pc = self.read_word(bus, RESET_VECTOR)?;
        // Only D and I are set by the reset: D to 0, I to 1. Section 3.11.
        self.st.p = (self.st.p & !flag::D) | flag::I;
        self.st.known = 0;
        self.st.mode = Mode::Run;
        self.st.nmi = false;
        self.st.irq = false;
        Ok(())
    }

    /// The entry to an interrupt, or BRK's after its two bytes: push the
    /// PC and P, set I, clear D and load the PC from `vector`. P is pushed
    /// with B set for BRK only. W65C02S datasheet of 2022-04-08, figure 2-2
    /// and table 7-1, "Initialized to binary mode (D=0) after reset and
    /// interrupts".
    ///
    /// The datasheet does not give an interrupt's bus cycles. BRK's in
    /// SingleStepTests' wdc65c02 set are the opcode, the signature byte,
    /// three pushes and the vector. The entry to an interrupt does the
    /// same with two reads at the PC in place of the first two, which the
    /// NMOS 6502 does.
    pub(crate) fn interrupt<B: Bus>(
        &mut self,
        bus: &mut B,
        vector: u16,
        brk: bool,
    ) -> Result<(), Stop> {
        let pc = self.st.pc;
        if !brk {
            self.discard(bus, pc)?;
            self.discard(bus, pc)?;
        }
        let [low, high] = self.st.pc.to_le_bytes();
        self.push(bus, high)?;
        self.push(bus, low)?;
        let p = self.pushed_p(brk);
        self.push(bus, p)?;
        self.st.p = (self.st.p | flag::I) & !flag::D;
        self.st.pc = self.read_word(bus, vector)?;
        Ok(())
    }

    /// P as PHP, BRK and the interrupts push it: with the bit that is
    /// always 1, B for BRK and PHP, and undefined flags as 0.
    pub(crate) fn pushed_p(&self, b: bool) -> u8 {
        let defined = (self.st.known as u8 & known::FLAGS as u8) | flag::D | flag::I;
        (self.st.p & defined) | flag::ONE | if b { flag::B } else { 0 }
    }

    // ---- bus cycles ----

    /// Read `addr` in the next bus cycle.
    pub(crate) fn read<B: Bus>(&mut self, bus: &mut B, addr: u16) -> Result<u8, Stop> {
        self.read_with(bus, addr, B::read)
    }

    /// Read `addr` in the next bus cycle, and throw the value away.
    pub(crate) fn discard<B: Bus>(&mut self, bus: &mut B, addr: u16) -> Result<(), Stop> {
        self.read_with(bus, addr, B::discard)?;
        Ok(())
    }

    /// Read `addr` in the next bus cycle with `read`, or from the journal
    /// where the cycle was read before.
    fn read_with<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u16,
        read: fn(&mut B, u16) -> Result<Answer<u8>, ComponentFault>,
    ) -> Result<u8, Stop> {
        if let Some(&value) = self.journal.get(self.cycle) {
            self.cycle += 1;
            return Ok(value);
        }
        match read(bus, addr)? {
            Answer::Now(value) => {
                self.journal.push(value);
                self.cycle += 1;
                Ok(value)
            }
            Answer::Io => Err(Stop::Io(Access::Read(addr))),
        }
    }

    /// Write `value` to `addr` in the next bus cycle.
    pub(crate) fn write<B: Bus>(&mut self, bus: &mut B, addr: u16, value: u8) -> Result<(), Stop> {
        if self.cycle < self.journal.len() {
            self.cycle += 1;
            return Ok(());
        }
        match bus.write(addr, value)? {
            Answer::Now(()) => {
                self.journal.push(0);
                self.cycle += 1;
                Ok(())
            }
            Answer::Io => Err(Stop::Io(Access::Write(addr, value))),
        }
    }

    /// Read a little-endian word at `addr` and the address after it.
    pub(crate) fn read_word<B: Bus>(&mut self, bus: &mut B, addr: u16) -> Result<u16, Stop> {
        let low = self.read(bus, addr)?;
        let high = self.read(bus, addr.wrapping_add(1))?;
        Ok(u16::from_le_bytes([low, high]))
    }

    /// Read the byte at the PC, and move the PC past it.
    pub(crate) fn fetch<B: Bus>(&mut self, bus: &mut B) -> Result<u8, Stop> {
        let value = self.read(bus, self.st.pc)?;
        self.st.pc = self.st.pc.wrapping_add(1);
        Ok(value)
    }

    /// The address on the stack's page that S points to.
    pub(crate) fn stack(&self) -> Result<u16, Stop> {
        Ok(0x100 | u16::from(self.s()?))
    }

    pub(crate) fn push<B: Bus>(&mut self, bus: &mut B, value: u8) -> Result<(), Stop> {
        let addr = self.stack()?;
        self.write(bus, addr, value)?;
        self.st.s = self.st.s.wrapping_sub(1);
        Ok(())
    }

    pub(crate) fn pull<B: Bus>(&mut self, bus: &mut B) -> Result<u8, Stop> {
        self.st.s = self.s()?.wrapping_add(1);
        self.read(bus, 0x100 | u16::from(self.st.s))
    }

    // ---- registers ----

    fn defined(&self, bit: u16, what: &'static str) -> Result<(), Stop> {
        if self.st.known & bit == 0 {
            return Err(Stop::Fault(ComponentFault::Undefined { what }));
        }
        Ok(())
    }

    pub(crate) fn a(&self) -> Result<u8, Stop> {
        self.defined(known::A, "the accumulator after reset, before firmware set it")?;
        Ok(self.st.a)
    }

    pub(crate) fn x(&self) -> Result<u8, Stop> {
        self.defined(known::X, "the X register after reset, before firmware set it")?;
        Ok(self.st.x)
    }

    pub(crate) fn y(&self) -> Result<u8, Stop> {
        self.defined(known::Y, "the Y register after reset, before firmware set it")?;
        Ok(self.st.y)
    }

    pub(crate) fn s(&self) -> Result<u8, Stop> {
        self.defined(known::S, "the stack pointer after reset, before firmware set it")?;
        Ok(self.st.s)
    }

    pub(crate) fn set_a(&mut self, value: u8) {
        self.st.a = value;
        self.st.known |= known::A;
    }

    pub(crate) fn set_x(&mut self, value: u8) {
        self.st.x = value;
        self.st.known |= known::X;
    }

    pub(crate) fn set_y(&mut self, value: u8) {
        self.st.y = value;
        self.st.known |= known::Y;
    }

    pub(crate) fn set_s(&mut self, value: u8) {
        self.st.s = value;
        self.st.known |= known::S;
    }

    /// Whether a flag of P is set, D and I included, without asking
    /// whether it is defined.
    pub(crate) fn has(&self, bit: u8) -> bool {
        self.st.p & bit != 0
    }

    /// A flag of P, which must be defined.
    pub(crate) fn flag(&self, bit: u8) -> Result<bool, Stop> {
        if u16::from(bit) & known::FLAGS != 0 {
            let what = match bit {
                flag::N => "the N flag after reset, before an instruction set it",
                flag::V => "the V flag after reset, before an instruction set it",
                flag::Z => "the Z flag after reset, before an instruction set it",
                _ => "the C flag after reset, before an instruction set it",
            };
            self.defined(u16::from(bit), what)?;
        }
        Ok(self.has(bit))
    }

    pub(crate) fn set_flag(&mut self, bit: u8, on: bool) {
        if on {
            self.st.p |= bit;
        } else {
            self.st.p &= !bit;
        }
        self.st.known |= u16::from(bit) & known::FLAGS;
    }

    /// Set N and Z from `value`.
    pub(crate) fn set_nz(&mut self, value: u8) {
        self.set_flag(flag::N, value & 0x80 != 0);
        self.set_flag(flag::Z, value == 0);
    }

    /// Set P from a byte pulled from the stack: every flag is defined
    /// after.
    pub(crate) fn set_p(&mut self, value: u8) {
        self.st.p = value & !(flag::ONE | flag::B);
        self.st.known |= known::FLAGS;
    }
}
