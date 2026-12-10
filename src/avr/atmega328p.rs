//! ATmega328P: memory map, interrupts and the top-level machine.
//!
//! Modelled peripherals: the three I/O ports, Timer/Counter0 and the
//! sleep-mode register. Every access to any other I/O register behaves like
//! plain memory and is recorded in [`Memory::accesses`].

use super::cpu::{Config, Cpu, flag};
use super::gpio::Port;
use super::timer0::Timer0;
use super::{Bus, Cycles, Fault};
use crate::loader::{LoadError, Segment};
use crate::sim::net::{NetId, Nets};
use crate::sim::{Clock, EventId, Scheduler, Time};

/// Flash size in 16-bit words (32 KiB).
pub const FLASH_WORDS: usize = 0x4000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x08FF;

/// Sleep mode control register.
pub const SMCR: u16 = 0x53;
const SMCR_SE: u8 = 1 << 0;
const SMCR_MODE: u8 = 0b1110;

/// MCU control register. Two of its bits change behaviour that is modelled
/// as fixed, so setting them is a fault.
const MCUCR: u16 = 0x55;
const MCUCR_IVSEL: u8 = 1 << 1;
const MCUCR_PUD: u8 = 1 << 4;

/// Clock prescaler register.
const CLKPR: u16 = 0x61;
const CLKPR_CLKPCE: u8 = 1 << 7;

/// Extra cycles between an interrupt and its handler when it wakes the CPU.
const WAKE_UP_CYCLES: u64 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccessKind {
    Read,
    Write,
}

/// One access to an I/O register that has no model behind it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// The CPU cycle during which the access happened. A write takes effect
    /// at the end of that cycle.
    pub cycle: u64,
    pub kind: AccessKind,
    pub addr: u16,
    /// The value read, or the register's value after the write.
    pub value: u8,
}

/// Flash, RAM and the I/O registers that have no model yet.
pub struct Memory {
    flash: Vec<u16>,
    data: Vec<u8>,
    /// Log of accesses to unmodelled I/O registers.
    pub accesses: Vec<Access>,
}

impl Memory {
    fn new() -> Self {
        Memory {
            // Erased flash reads as all ones.
            flash: vec![0xFFFF; FLASH_WORDS],
            data: vec![0; usize::from(RAM_END) + 1],
            accesses: Vec::new(),
        }
    }

    /// Read data memory without side effects, for tests and debuggers.
    pub fn peek(&self, addr: u16) -> Option<u8> {
        self.data.get(usize::from(addr)).copied()
    }

    /// Read one word of flash.
    pub fn flash_word(&self, word_addr: u32) -> Option<u16> {
        self.flash.get(word_addr as usize).copied()
    }

    fn log(&mut self, kind: AccessKind, addr: u16, cycle: u64) {
        if addr < RAM_START {
            let value = self.data[usize::from(addr)];
            self.accesses.push(Access { cycle, kind, addr, value });
        }
    }

    fn check(addr: u16) -> Result<usize, Fault> {
        if addr <= RAM_END { Ok(usize::from(addr)) } else { Err(Fault::BadDataAddress { addr }) }
    }
}

/// What the CPU sees while it executes one instruction.
struct InstructionBus<'a> {
    mem: &'a mut Memory,
    timer0: &'a mut Timer0,
    ports: &'a mut [Port; 3],
    nets: &'a mut Nets,
    clock: &'a Clock,
    smcr: &'a mut u8,
    /// Cycle at which the instruction started.
    start: u64,
    /// A peripheral register was written, so interrupt state and wake-up
    /// times must be worked out again.
    peripherals_changed: &'a mut bool,
}

impl InstructionBus<'_> {
    /// When the input synchroniser captured the pins for a read in `cycle`:
    /// half a clock period before the cycle starts. This is why a pin read
    /// by the instruction right after the one that changed it still shows
    /// the old level.
    fn pin_sample_time(&self, cycle: u64) -> Time {
        let end = self.clock.time_of_edge(cycle);
        let start = self.clock.time_of_edge(cycle.saturating_sub(1));
        Time::from_ps((start.as_ps() + end.as_ps()) / 2)
    }

    /// Writes that would change behaviour the model treats as fixed.
    fn check_unmodelled_write(addr: u16, value: u8) -> Result<(), Fault> {
        match addr {
            MCUCR if value & MCUCR_PUD != 0 => Err(Fault::Unmodelled { what: "the global pull-up disable (PUD)" }),
            MCUCR if value & MCUCR_IVSEL != 0 => {
                Err(Fault::Unmodelled { what: "moving the interrupt vectors (IVSEL)" })
            }
            CLKPR if value & !CLKPR_CLKPCE != 0 => {
                Err(Fault::Unmodelled { what: "changing the clock prescaler (CLKPR)" })
            }
            _ => Ok(()),
        }
    }
}

impl Bus for InstructionBus<'_> {
    fn fetch(&mut self, word_addr: u32) -> Result<u16, Fault> {
        self.mem.flash_word(word_addr).ok_or(Fault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16, cycle: Cycles) -> Result<u8, Fault> {
        let cycle = self.start + u64::from(cycle);
        if Timer0::owns(addr) {
            return Ok(self.timer0.read(addr, cycle));
        }
        if addr == SMCR {
            return Ok(*self.smcr);
        }
        if let Some(port) = self.ports.iter().find(|port| port.owns(addr)) {
            return Ok(port.read(addr, self.nets, self.pin_sample_time(cycle)));
        }
        let index = Memory::check(addr)?;
        self.mem.log(AccessKind::Read, addr, cycle);
        Ok(self.mem.data[index])
    }

    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), Fault> {
        let cycle = self.start + u64::from(cycle);
        if Timer0::owns(addr) {
            *self.peripherals_changed = true;
            return self.timer0.write(addr, value, cycle + 1);
        }
        if addr == SMCR {
            *self.smcr = value & (SMCR_SE | SMCR_MODE);
            return Ok(());
        }
        if let Some(port) = self.ports.iter_mut().find(|port| port.owns(addr)) {
            port.write(addr, value, self.nets, self.clock.time_of_edge(cycle + 1));
            return Ok(());
        }
        Self::check_unmodelled_write(addr, value)?;
        let index = Memory::check(addr)?;
        self.mem.data[index] = value;
        self.mem.log(AccessKind::Write, addr, cycle);
        Ok(())
    }

    fn write_bit(&mut self, addr: u16, bit: u8, value: bool, cycle: Cycles) -> Result<(), Fault> {
        let cycle = self.start + u64::from(cycle);
        if Timer0::owns(addr) {
            *self.peripherals_changed = true;
            return self.timer0.write_bit(addr, bit, value, cycle + 1);
        }
        if let Some(port) = self.ports.iter_mut().find(|port| port.owns(addr)) {
            port.write_bit(addr, bit, value, self.nets, self.clock.time_of_edge(cycle + 1));
            return Ok(());
        }
        let index = Memory::check(addr)?;
        if value {
            self.mem.data[index] |= 1 << bit;
        } else {
            self.mem.data[index] &= !(1 << bit);
        }
        self.mem.log(AccessKind::Write, addr, cycle);
        Ok(())
    }

    fn sleep(&mut self) -> Result<bool, Fault> {
        if *self.smcr & SMCR_SE == 0 {
            return Ok(false);
        }
        if *self.smcr & SMCR_MODE != 0 {
            // The deeper modes stop clocks that the timers run from.
            return Err(Fault::Unmodelled { what: "sleep modes other than idle" });
        }
        Ok(true)
    }
}

/// Why a run returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Nothing can happen any more: the CPU is in a loop that jumps to
    /// itself, or asleep, and no interrupt can arrive.
    Halted,
    /// The cycle budget or deadline was reached first.
    CycleLimit,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Event {
    Timer0,
}

pub struct Mcu {
    pub cpu: Cpu,
    pub mem: Memory,
    pub timer0: Timer0,
    /// The nets of the board. Each port pin has its own net, named like
    /// `PB5`; external hardware attaches drivers to those.
    // TODO: nets belong to a board, not to one chip. Move them out when
    // there is a board to hold them.
    pub nets: Nets,
    ports: [Port; 3],
    /// CPU clock cycles since reset.
    pub cycles: u64,
    clock: Clock,
    scheduler: Scheduler<Event>,
    timer0_wake: Option<EventId>,
    /// The cycle of the earliest scheduled event.
    next_event_cycle: u64,
    /// Pending interrupt requests, one bit per vector number.
    interrupts: u32,
    smcr: u8,
}

impl Mcu {
    /// A chip whose CPU clock runs at `clock_hz`.
    ///
    /// The clock prescaler register (CLKPR) is not modelled, so this is the
    /// frequency after any division the fuses select.
    pub fn new(clock_hz: u64) -> Self {
        let config = Config { pc_mask: FLASH_WORDS as u32 - 1, sp_reset: RAM_END };
        let mut nets = Nets::new();
        let ports = [
            Port::new(&mut nets, 'B', 0x23, 0xFF),
            Port::new(&mut nets, 'C', 0x26, 0x7F), // PC6 is the reset pin; there is no PC7
            Port::new(&mut nets, 'D', 0x29, 0xFF),
        ];
        Mcu {
            cpu: Cpu::new(config),
            mem: Memory::new(),
            timer0: Timer0::new(),
            nets,
            ports,
            cycles: 0,
            clock: Clock::new(clock_hz),
            scheduler: Scheduler::new(),
            timer0_wake: None,
            next_event_cycle: u64::MAX,
            interrupts: 0,
            smcr: 0,
        }
    }

    /// Write bytes into flash at a byte address.
    pub fn load_flash(&mut self, addr: u32, bytes: &[u8]) -> Result<(), LoadError> {
        let end = addr as usize + bytes.len();
        if end > FLASH_WORDS * 2 {
            return Err(LoadError::OutOfRange { addr, len: bytes.len() });
        }
        for (i, &byte) in bytes.iter().enumerate() {
            let byte_addr = addr as usize + i;
            let mut word = self.mem.flash[byte_addr / 2].to_le_bytes();
            word[byte_addr % 2] = byte;
            self.mem.flash[byte_addr / 2] = u16::from_le_bytes(word);
        }
        Ok(())
    }

    /// Load a firmware image, as returned by the functions in [`crate::loader`].
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            self.load_flash(segment.addr, &segment.data)?;
        }
        Ok(())
    }

    /// The net of a port pin, by name: `"PB5"`, `"PD2"`.
    pub fn pin(&self, name: &str) -> Option<NetId> {
        let &[b'P', letter @ b'B'..=b'D', bit @ b'0'..=b'7'] = name.as_bytes() else {
            return None;
        };
        Some(self.ports[usize::from(letter - b'B')].net(bit - b'0'))
    }

    /// The current simulation time.
    pub fn now(&self) -> Time {
        self.clock.time_of_edge(self.cycles)
    }

    /// The time at which the given CPU cycle starts.
    pub fn time_of_cycle(&self, cycle: u64) -> Time {
        self.clock.time_of_edge(cycle)
    }

    /// Do the next thing: enter an interrupt handler, or execute one
    /// instruction. A sleeping CPU with nothing to wake it does nothing.
    pub fn step(&mut self) -> Result<(), Fault> {
        self.advance(u64::MAX).map(|_| ())
    }

    /// Run until nothing more can happen or `max_cycles` more cycles have
    /// passed. The last instruction may run a few cycles past the limit.
    pub fn run(&mut self, max_cycles: u64) -> Result<Stop, Fault> {
        self.run_to_cycle(self.cycles.saturating_add(max_cycles))
    }

    /// Run until nothing more can happen or the given time is reached.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        self.run_to_cycle(self.clock.edge_at_or_after(deadline))
    }

    fn run_to_cycle(&mut self, limit: u64) -> Result<Stop, Fault> {
        while self.cycles < limit {
            if self.advance(limit)? {
                return Ok(Stop::Halted);
            }
        }
        Ok(Stop::CycleLimit)
    }

    /// One iteration of the main loop. Returns true when the machine has
    /// halted for good. Never skips idle time past `limit`.
    fn advance(&mut self, limit: u64) -> Result<bool, Fault> {
        if self.cycles >= self.next_event_cycle {
            self.dispatch_events();
        }

        if self.interrupts != 0 && self.cpu.can_interrupt() {
            let vector = self.interrupts.trailing_zeros();
            if self.cpu.sleeping {
                self.cycles += WAKE_UP_CYCLES;
            }
            let mut changed = false;
            let mut bus = InstructionBus {
                mem: &mut self.mem,
                timer0: &mut self.timer0,
                ports: &mut self.ports,
                nets: &mut self.nets,
                clock: &self.clock,
                smcr: &mut self.smcr,
                start: self.cycles,
                peripherals_changed: &mut changed,
            };
            let cycles = self.cpu.interrupt(&mut bus, vector * 2)?;
            self.cycles += u64::from(cycles);
            self.timer0.acknowledge(vector);
            self.update_timer0();
            return Ok(false);
        }

        if self.cpu.sleeping {
            return Ok(self.idle_until(limit));
        }

        let (pc, sp, start) = (self.cpu.pc, self.cpu.sp, self.cycles);
        let mut changed = false;
        let mut bus = InstructionBus {
            mem: &mut self.mem,
            timer0: &mut self.timer0,
            ports: &mut self.ports,
            nets: &mut self.nets,
            clock: &self.clock,
            smcr: &mut self.smcr,
            start: self.cycles,
            peripherals_changed: &mut changed,
        };
        let cycles = self.cpu.step(&mut bus)?;
        self.cycles += u64::from(cycles);
        if changed {
            self.update_timer0();
        }

        // An instruction that jumps to itself changes nothing, so its
        // repetitions can be skipped, as long as the skipping stops at a
        // point where the instruction would have ended anyway.
        if self.cpu.pc == pc && self.cpu.sp == sp && !self.cpu.sleeping {
            let interruptible = self.cpu.flag(flag::I);
            if !interruptible || (self.interrupts == 0 && self.next_event_cycle == u64::MAX) {
                return Ok(true);
            }
            let period = self.cycles - start;
            let target = self.next_event_cycle.min(limit);
            if self.interrupts == 0 && target > self.cycles {
                self.cycles += (target - self.cycles).div_ceil(period) * period;
            }
        }
        Ok(false)
    }

    /// The CPU is asleep: skip to the next event. Returns true if there is
    /// nothing that could ever wake it.
    fn idle_until(&mut self, limit: u64) -> bool {
        if !self.cpu.flag(flag::I) || self.next_event_cycle == u64::MAX {
            return true;
        }
        self.cycles = self.cycles.max(self.next_event_cycle.min(limit));
        false
    }

    fn dispatch_events(&mut self) {
        let now = self.now();
        while let Some((_, event)) = self.scheduler.pop_due(now) {
            match event {
                Event::Timer0 => {
                    self.timer0_wake = None;
                    self.update_timer0();
                }
            }
        }
        self.refresh_next_event();
    }

    /// Bring Timer0 up to the current cycle, work out which interrupts it is
    /// requesting, and schedule a wake-up for when that will next change.
    fn update_timer0(&mut self) {
        self.timer0.sync(self.cycles);
        const MASK: u32 = 0b111 << super::timer0::VECTOR_COMPA;
        self.interrupts = (self.interrupts & !MASK) | self.timer0.interrupts(self.cycles);

        if let Some(id) = self.timer0_wake.take() {
            self.scheduler.cancel(id);
        }
        if let Some(cycle) = self.timer0.next_wake(self.cycles) {
            let time = self.clock.time_of_edge(cycle);
            self.timer0_wake = Some(self.scheduler.schedule(time, Event::Timer0));
        }
        self.refresh_next_event();
    }

    fn refresh_next_event(&mut self) {
        self.next_event_cycle = match self.scheduler.next_time() {
            Some(time) => self.clock.edge_at_or_after(time),
            None => u64::MAX,
        };
    }
}
