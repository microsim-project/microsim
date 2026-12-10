//! ATmega328P: memory map, interrupts and the top-level machine.
//!
//! Modelled peripherals: the three I/O ports, Timer/Counter0, USART0 and
//! the sleep-mode register. Every access to any other I/O register behaves
//! like plain memory and is recorded in [`Memory::accesses`].

use super::cpu::{Config, Cpu, flag};
use super::gpio::Port;
use super::timer0::Timer0;
use super::usart::state_machine::StateMachineUsart;
use super::usart::tasks::AsyncUsart;
use super::usart::{self, Usart};
use super::{Bus, Cycles, Fault};
use crate::loader::{LoadError, Segment};
use crate::sim::net::{Drive, DriverId, NetId, Nets};
use crate::sim::task::Cx;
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

/// Which of the two experimental USART implementations to use. They must
/// behave identically.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UsartKind {
    StateMachine,
    Async,
}

/// Why a run returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Nothing can happen any more: the CPU is in a loop that jumps to
    /// itself, or asleep, no interrupt can arrive, and no event is pending.
    Halted,
    /// The cycle budget or deadline was reached first.
    CycleLimit,
}

enum Event {
    Timer0,
    Usart,
    /// A stimulus from outside the chip, scheduled ahead of time.
    Drive { driver: DriverId, drive: Drive },
}

const PORT_D: usize = 2;
const RXD_BIT: u8 = 0;
const TXD_BIT: u8 = 1;

/// Everything on the chip except the CPU core.
pub struct Chip {
    pub mem: Memory,
    pub timer0: Timer0,
    /// The nets of the board. Each port pin has its own net, named like
    /// `PB5`; external hardware attaches drivers to those.
    // TODO: nets belong to a board, not to one chip. Move them out when
    // there is a board to hold them.
    pub nets: Nets,
    ports: [Port; 3],
    usart: Box<dyn Usart>,
    rxd: NetId,
    clock: Clock,
    scheduler: Scheduler<Event>,
    timer0_wake: Option<EventId>,
    usart_wake: Option<EventId>,
    /// The cycle of the earliest scheduled event.
    next_event_cycle: u64,
    /// Interrupt requests, one bit per vector number, as of the last time
    /// each peripheral was looked at.
    interrupts: u32,
    smcr: u8,
    /// Cycle at which the instruction being executed started.
    instruction_start: u64,
}

impl Chip {
    fn new(clock_hz: u64, usart_kind: UsartKind) -> Self {
        let mut nets = Nets::new();
        let ports = [
            Port::new(&mut nets, 'B', 0x23, 0xFF),
            Port::new(&mut nets, 'C', 0x26, 0x7F), // PC6 is the reset pin; there is no PC7
            Port::new(&mut nets, 'D', 0x29, 0xFF),
        ];
        let rxd = ports[PORT_D].net(RXD_BIT);
        let txd = nets.add_driver(ports[PORT_D].net(TXD_BIT));
        nets.watch(rxd);
        let usart: Box<dyn Usart> = match usart_kind {
            UsartKind::StateMachine => Box::new(StateMachineUsart::new(txd, rxd)),
            UsartKind::Async => Box::new(AsyncUsart::new(txd, rxd)),
        };
        Chip {
            mem: Memory::new(),
            timer0: Timer0::new(),
            nets,
            ports,
            usart,
            rxd,
            clock: Clock::new(clock_hz),
            scheduler: Scheduler::new(),
            timer0_wake: None,
            usart_wake: None,
            next_event_cycle: u64::MAX,
            interrupts: 0,
            smcr: 0,
            instruction_start: 0,
        }
    }

    /// Bring every peripheral up to `cycle`: run the events that are due,
    /// in time order, and tell peripherals about net changes they watch.
    ///
    /// This runs between instructions and also before every bus access, so
    /// an instruction never sees state older than the cycle of its access.
    fn settle(&mut self, cycle: u64) {
        if cycle < self.next_event_cycle && !self.nets.has_changes() {
            return;
        }
        let now = self.clock.time_of_edge(cycle);
        self.deliver_net_changes(cycle);
        while let Some((time, event)) = self.scheduler.pop_due(now) {
            // Each event is handled at its own time, not at `cycle`.
            let at = self.clock.edge_at_or_after(time);
            match event {
                Event::Timer0 => {
                    self.timer0_wake = None;
                    self.refresh_timer0(at);
                }
                Event::Usart => {
                    self.usart_wake = None;
                    self.usart.run(&mut Cx { cycle: at, nets: &mut self.nets, clock: &self.clock });
                    self.refresh_usart(at);
                }
                Event::Drive { driver, drive } => self.nets.drive(driver, drive, time),
            }
            self.deliver_net_changes(at);
        }
        self.refresh_next_event();
    }

    fn deliver_net_changes(&mut self, cycle: u64) {
        while let Some(net) = self.nets.take_change() {
            if net == self.rxd {
                self.usart.rx_changed(&mut Cx { cycle, nets: &mut self.nets, clock: &self.clock });
                self.refresh_usart(cycle);
            }
        }
    }

    /// Catch Timer0 up, note its interrupt requests, and schedule a wake-up
    /// for when they will next change.
    fn refresh_timer0(&mut self, cycle: u64) {
        let cycle = cycle.max(self.timer0.synced());
        self.timer0.sync(cycle);
        const MASK: u32 = 0b111 << super::timer0::VECTOR_COMPA;
        self.interrupts = (self.interrupts & !MASK) | self.timer0.interrupts(cycle);

        if let Some(id) = self.timer0_wake.take() {
            self.scheduler.cancel(id);
        }
        if let Some(wake) = self.timer0.next_wake(cycle) {
            self.timer0_wake = Some(self.scheduler.schedule(self.clock.time_of_edge(wake), Event::Timer0));
        }
        self.refresh_next_event();
    }

    /// The same for the USART, plus handing its pins over or back.
    fn refresh_usart(&mut self, cycle: u64) {
        const MASK: u32 = 0b111 << usart::VECTOR_RX;
        self.interrupts = (self.interrupts & !MASK) | self.usart.interrupts(cycle);

        let (tx, rx) = self.usart.pins_taken();
        let time = self.clock.time_of_edge(cycle);
        self.ports[PORT_D].set_overrides(u8::from(tx) << TXD_BIT, u8::from(rx) << RXD_BIT, &mut self.nets, time);

        if let Some(id) = self.usart_wake.take() {
            self.scheduler.cancel(id);
        }
        if let Some(wake) = self.usart.next_wake(cycle) {
            self.usart_wake = Some(self.scheduler.schedule(self.clock.time_of_edge(wake), Event::Usart));
        }
        self.refresh_next_event();
    }

    fn refresh_next_event(&mut self) {
        self.next_event_cycle = match self.scheduler.next_time() {
            Some(time) => self.clock.edge_at_or_after(time),
            None => u64::MAX,
        };
    }

    /// The CPU has entered the handler for `vector`.
    fn acknowledge(&mut self, vector: u32, cycle: u64) {
        self.timer0.acknowledge(vector);
        self.usart.acknowledge(vector);
        self.refresh_timer0(cycle);
        self.refresh_usart(cycle);
    }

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

impl Bus for Chip {
    fn fetch(&mut self, word_addr: u32) -> Result<u16, Fault> {
        self.mem.flash_word(word_addr).ok_or(Fault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16, cycle: Cycles) -> Result<u8, Fault> {
        if addr >= RAM_START {
            return Memory::check(addr).map(|index| self.mem.data[index]);
        }
        let cycle = self.instruction_start + u64::from(cycle);
        self.settle(cycle);
        if Timer0::owns(addr) {
            return Ok(self.timer0.read(addr, cycle));
        }
        if usart::Regs::owns(addr) {
            let value = self.usart.read(addr, &mut Cx { cycle, nets: &mut self.nets, clock: &self.clock });
            self.refresh_usart(cycle);
            return Ok(value);
        }
        if addr == SMCR {
            return Ok(self.smcr);
        }
        if let Some(port) = self.ports.iter().find(|port| port.owns(addr)) {
            return Ok(port.read(addr, &self.nets, self.pin_sample_time(cycle)));
        }
        self.mem.log(AccessKind::Read, addr, cycle);
        Ok(self.mem.data[usize::from(addr)])
    }

    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), Fault> {
        if addr >= RAM_START {
            return Memory::check(addr).map(|index| self.mem.data[index] = value);
        }
        let cycle = self.instruction_start + u64::from(cycle);
        // The write takes effect at the edge that ends its cycle. Events at
        // that same edge still see the old value.
        let edge = cycle + 1;
        self.settle(edge);
        if Timer0::owns(addr) {
            self.timer0.write(addr, value, edge)?;
            self.refresh_timer0(edge);
        } else if usart::Regs::owns(addr) {
            self.usart.write(addr, value, &mut Cx { cycle: edge, nets: &mut self.nets, clock: &self.clock })?;
            self.refresh_usart(edge);
        } else if addr == SMCR {
            self.smcr = value & (SMCR_SE | SMCR_MODE);
        } else if let Some(port) = self.ports.iter_mut().find(|port| port.owns(addr)) {
            port.write(addr, value, &mut self.nets, self.clock.time_of_edge(edge));
        } else {
            Self::check_unmodelled_write(addr, value)?;
            self.mem.data[usize::from(addr)] = value;
            self.mem.log(AccessKind::Write, addr, cycle);
        }
        // A pin the chip just changed may be one a peripheral watches.
        self.settle(edge);
        Ok(())
    }

    fn write_bit(&mut self, addr: u16, bit: u8, value: bool, cycle: Cycles) -> Result<(), Fault> {
        let cycle = self.instruction_start + u64::from(cycle);
        let edge = cycle + 1;
        self.settle(edge);
        if Timer0::owns(addr) {
            self.timer0.write_bit(addr, bit, value, edge)?;
            self.refresh_timer0(edge);
        } else if let Some(port) = self.ports.iter_mut().find(|port| port.owns(addr)) {
            port.write_bit(addr, bit, value, &mut self.nets, self.clock.time_of_edge(edge));
        } else {
            let index = Memory::check(addr)?;
            if value {
                self.mem.data[index] |= 1 << bit;
            } else {
                self.mem.data[index] &= !(1 << bit);
            }
            self.mem.log(AccessKind::Write, addr, cycle);
        }
        self.settle(edge);
        Ok(())
    }

    fn sleep(&mut self) -> Result<bool, Fault> {
        if self.smcr & SMCR_SE == 0 {
            return Ok(false);
        }
        if self.smcr & SMCR_MODE != 0 {
            // The deeper modes stop clocks that the timers run from.
            return Err(Fault::Unmodelled { what: "sleep modes other than idle" });
        }
        Ok(true)
    }
}

pub struct Mcu {
    pub cpu: Cpu,
    pub chip: Chip,
    /// CPU clock cycles since reset.
    pub cycles: u64,
}

impl Mcu {
    /// A chip whose CPU clock runs at `clock_hz`.
    ///
    /// The clock prescaler register (CLKPR) is not modelled, so this is the
    /// frequency after any division the fuses select.
    pub fn new(clock_hz: u64) -> Self {
        Self::with_usart(clock_hz, UsartKind::StateMachine)
    }

    pub fn with_usart(clock_hz: u64, usart_kind: UsartKind) -> Self {
        let config = Config { pc_mask: FLASH_WORDS as u32 - 1, sp_reset: RAM_END };
        Mcu { cpu: Cpu::new(config), chip: Chip::new(clock_hz, usart_kind), cycles: 0 }
    }

    /// Write bytes into flash at a byte address.
    pub fn load_flash(&mut self, addr: u32, bytes: &[u8]) -> Result<(), LoadError> {
        let end = addr as usize + bytes.len();
        if end > FLASH_WORDS * 2 {
            return Err(LoadError::OutOfRange { addr, len: bytes.len() });
        }
        let flash = &mut self.chip.mem.flash;
        for (i, &byte) in bytes.iter().enumerate() {
            let byte_addr = addr as usize + i;
            let mut word = flash[byte_addr / 2].to_le_bytes();
            word[byte_addr % 2] = byte;
            flash[byte_addr / 2] = u16::from_le_bytes(word);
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
        Some(self.chip.ports[usize::from(letter - b'B')].net(bit - b'0'))
    }

    /// The current simulation time.
    pub fn now(&self) -> Time {
        self.chip.clock.time_of_edge(self.cycles)
    }

    /// The time at which the given CPU cycle starts.
    pub fn time_of_cycle(&self, cycle: u64) -> Time {
        self.chip.clock.time_of_edge(cycle)
    }

    /// Change a driver at a future time. This is how a test or an external
    /// device puts a waveform on a net with exact timing.
    pub fn schedule_drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        assert!(time >= self.now(), "cannot schedule a change in the past");
        self.chip.scheduler.schedule(time, Event::Drive { driver, drive });
        self.chip.refresh_next_event();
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
        self.run_to_cycle(self.chip.clock.edge_at_or_after(deadline))
    }

    fn run_to_cycle(&mut self, limit: u64) -> Result<Stop, Fault> {
        let mut stop = Stop::CycleLimit;
        while self.cycles < limit {
            if self.advance(limit)? {
                stop = Stop::Halted;
                break;
            }
        }
        // Leave nothing half done: the caller may look at nets and drive
        // them at the current time.
        self.chip.settle(self.cycles);
        Ok(stop)
    }

    /// One iteration of the main loop. Returns true when the machine has
    /// halted for good. Never skips idle time past `limit`.
    fn advance(&mut self, limit: u64) -> Result<bool, Fault> {
        self.chip.settle(self.cycles);

        if self.chip.interrupts != 0 && self.cpu.can_interrupt() {
            let vector = self.chip.interrupts.trailing_zeros();
            if self.cpu.sleeping {
                self.cycles += WAKE_UP_CYCLES;
            }
            self.chip.instruction_start = self.cycles;
            let cycles = self.cpu.interrupt(&mut self.chip, vector * 2)?;
            self.cycles += u64::from(cycles);
            self.chip.acknowledge(vector, self.cycles);
            return Ok(false);
        }

        if self.cpu.sleeping {
            return Ok(self.idle_until(limit));
        }

        let (pc, sp, start) = (self.cpu.pc, self.cpu.sp, self.cycles);
        self.chip.instruction_start = start;
        let cycles = self.cpu.step(&mut self.chip)?;
        self.cycles += u64::from(cycles);

        // An instruction that jumps to itself changes nothing, so its
        // repetitions can be skipped, as long as the skipping stops at a
        // point where the instruction would have ended anyway.
        if self.cpu.pc == pc && self.cpu.sp == sp && !self.cpu.sleeping {
            let period = self.cycles - start;
            return Ok(self.idle_in_steps(period, limit));
        }
        Ok(false)
    }

    /// The CPU is asleep: skip to the next event.
    fn idle_until(&mut self, limit: u64) -> bool {
        self.idle_in_steps(1, limit)
    }

    /// Nothing changes until the next event: skip there in steps of
    /// `period` cycles. Returns true if no event is pending and no interrupt
    /// can be taken, so that nothing will ever change again.
    fn idle_in_steps(&mut self, period: u64, limit: u64) -> bool {
        let interrupt_ready = self.chip.interrupts != 0 && self.cpu.flag(flag::I);
        if interrupt_ready || self.chip.nets.has_changes() {
            return false;
        }
        if self.chip.next_event_cycle == u64::MAX {
            return true;
        }
        let target = self.chip.next_event_cycle.min(limit);
        if target > self.cycles {
            self.cycles += (target - self.cycles).div_ceil(period) * period;
        }
        false
    }
}
