//! ATmega328P: memory map, interrupts and the top-level machine.
//!
//! Modelled peripherals: the three I/O ports, Timer/Counter0, USART0, the
//! sleep-mode register and the clock prescaler. Every access to any other
//! I/O register behaves like plain memory and is recorded in
//! [`Memory::accesses`].
//!
//! The chip is a device in a [`Sim`]. Its peripherals read the nets and
//! change their own registers; what they want changed outside the chip
//! (pin drivers, the clock frequency) they ask for as effects, which the
//! simulation applies after they have run.

use super::cpu::{Config, Cpu, flag};
use super::gpio::Port;
use super::timer0::Timer0;
use super::usart::state_machine::StateMachineUsart;
use super::usart::tasks::AsyncUsart;
use super::usart::{self, Usart};
use super::{Bus, Cycles, Fault};
use crate::loader::{LoadError, Segment};
use std::ops::{Deref, DerefMut};

use crate::sim::net::{Drive, DriverId, NetId, Nets};
use crate::sim::{Activity, Clock, ClockId, Cx, Device, DeviceCx, DeviceId, Effect, Id, Reason, Sim, Time, Wakeable};

pub use crate::sim::Stop;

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
///
/// Changing the division takes two writes: one that sets only CLKPCE, then
/// within four cycles one that clears it and gives the new CLKPS value.
/// Any other write is ignored, as on the chip.
// TODO: measure on hardware: exactly how long the window after CLKPCE is,
// and at which edge the new frequency starts. The datasheet only says it
// takes between one old plus one new period and one old plus two new ones.
// The model uses the shorter.
const CLKPR: u16 = 0x61;
const CLKPR_CLKPCE: u8 = 1 << 7;
const CLKPR_CLKPS: u8 = 0b1111;
/// Cycles for which CLKPCE stays set after it is written.
const CLKPCE_CYCLES: u64 = 4;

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

const PORT_D: usize = 2;
const RXD_BIT: u8 = 0;
const TXD_BIT: u8 = 1;

/// Everything on the chip except the CPU core.
pub struct Chip {
    pub mem: Memory,
    pub timer0: Timer0,
    ports: [Port; 3],
    usart: Box<dyn Usart>,
    rxd: NetId,
    /// The CPU clock, which is also what the peripherals count.
    clock: ClockId,
    /// Frequency of the clock source, before the prescaler.
    source_hz: u64,
    /// The CLKPS bits of the clock prescaler register.
    clkps: u8,
    /// While CLKPCE is set: the first cycle in which it is clear again.
    clkpce_until: Option<u64>,
    /// The next cycle at which a peripheral has something to do.
    wake_at: Option<u64>,
    /// Interrupt requests, one bit per vector number, as of the last time
    /// the peripherals were looked at.
    interrupts: u32,
    smcr: u8,
    /// Cycle at which the instruction being executed started.
    instruction_start: u64,
    /// The instruction being executed accessed an I/O register, so what the
    /// simulation has pending may have changed.
    touched_io: bool,
    /// Kept between uses to avoid allocating.
    effects: Vec<Effect>,
}

impl Chip {
    /// Bring what the chip derives from its peripherals up to `cycle`:
    /// interrupt requests, who drives the USART pins, and when a peripheral
    /// next has something to do.
    fn refresh(&mut self, cycle: u64, cx: &mut Cx) {
        let timer_cycle = cycle.max(self.timer0.synced());
        self.timer0.sync(timer_cycle);
        self.interrupts = self.timer0.interrupts(timer_cycle) | self.usart.interrupts(cycle);

        let (tx, rx) = self.usart.pins_taken();
        self.ports[PORT_D].set_overrides(u8::from(tx) << TXD_BIT, u8::from(rx) << RXD_BIT, cx);

        let wakes = [self.timer0.next_wake(timer_cycle), self.usart.next_wake(cycle)];
        self.wake_at = wakes.into_iter().flatten().min();
    }

    fn wake_edge(&self) -> Option<(ClockId, u64)> {
        self.wake_at.map(|cycle| (self.clock, cycle))
    }

    /// When the input synchroniser captured the pins for a read in `cycle`:
    /// half a clock period before the cycle starts. This is why a pin read
    /// by the instruction right after the one that changed it still shows
    /// the old level.
    fn pin_sample_time(clock: &Clock, cycle: u64) -> Time {
        let end = clock.time_of_edge(cycle);
        let start = clock.time_of_edge(cycle.saturating_sub(1));
        Time::from_ps((start.as_ps() + end.as_ps()) / 2)
    }

    /// Read an I/O register during `cx.cycle`.
    fn read_io(&mut self, addr: u16, cx: &mut Cx) -> u8 {
        if Timer0::owns(addr) {
            return self.timer0.read(addr, cx.cycle);
        }
        if usart::Regs::owns(addr) {
            return self.usart.read(addr, cx);
        }
        if addr == SMCR {
            return self.smcr;
        }
        if addr == CLKPR {
            let armed = self.clkpce_until.is_some_and(|until| cx.cycle < until);
            return self.clkps | if armed { CLKPR_CLKPCE } else { 0 };
        }
        if let Some(port) = self.ports.iter().find(|port| port.owns(addr)) {
            return port.read(addr, cx.nets, Self::pin_sample_time(cx.clock, cx.cycle));
        }
        self.mem.log(AccessKind::Read, addr, cx.cycle);
        self.mem.data[usize::from(addr)]
    }

    /// Write an I/O register. The write takes effect at the edge `cx.cycle`,
    /// which ends the cycle of the access.
    fn write_io(&mut self, addr: u16, value: u8, cx: &mut Cx) -> Result<(), Fault> {
        if Timer0::owns(addr) {
            self.timer0.write(addr, value, cx.cycle)?;
        } else if usart::Regs::owns(addr) {
            self.usart.write(addr, value, cx)?;
        } else if addr == SMCR {
            self.smcr = value & (SMCR_SE | SMCR_MODE);
        } else if addr == CLKPR {
            self.write_clkpr(value, cx)?;
        } else if let Some(port) = self.ports.iter_mut().find(|port| port.owns(addr)) {
            port.write(addr, value, cx);
        } else {
            Self::check_unmodelled_write(addr, value)?;
            self.mem.data[usize::from(addr)] = value;
            self.mem.log(AccessKind::Write, addr, cx.cycle - 1);
        }
        Ok(())
    }

    /// SBI or CBI on an I/O register.
    fn write_bit_io(&mut self, addr: u16, bit: u8, value: bool, cx: &mut Cx) -> Result<(), Fault> {
        if Timer0::owns(addr) {
            self.timer0.write_bit(addr, bit, value, cx.cycle)?;
        } else if let Some(port) = self.ports.iter_mut().find(|port| port.owns(addr)) {
            port.write_bit(addr, bit, value, cx);
        } else {
            let index = Memory::check(addr)?;
            if value {
                self.mem.data[index] |= 1 << bit;
            } else {
                self.mem.data[index] &= !(1 << bit);
            }
            self.mem.log(AccessKind::Write, addr, cx.cycle - 1);
        }
        Ok(())
    }

    fn write_clkpr(&mut self, value: u8, cx: &mut Cx) -> Result<(), Fault> {
        let armed = self.clkpce_until.is_some_and(|until| cx.cycle <= until);
        if value == CLKPR_CLKPCE {
            self.clkpce_until = Some(cx.cycle + CLKPCE_CYCLES);
        } else if armed && value & CLKPR_CLKPCE == 0 {
            let clkps = value & CLKPR_CLKPS;
            if clkps > 8 {
                return Err(Fault::Unmodelled { what: "a reserved clock prescaler setting (CLKPS)" });
            }
            let division = 1 << clkps;
            if !self.source_hz.is_multiple_of(division) {
                return Err(Fault::Unmodelled { what: "a prescaled clock that is not a whole number of hertz" });
            }
            self.clkps = clkps;
            self.clkpce_until = None;
            // The cycle that starts at the edge of the write is the last
            // one at the old frequency.
            let from_edge = cx.cycle + 1;
            cx.effects.push(Effect::SetFrequency { clock: self.clock, from_edge, hz: self.source_hz / division });
        }
        Ok(())
    }

    /// Writes that would change behaviour the model treats as fixed.
    fn check_unmodelled_write(addr: u16, value: u8) -> Result<(), Fault> {
        match addr {
            MCUCR if value & MCUCR_PUD != 0 => Err(Fault::Unmodelled { what: "the global pull-up disable (PUD)" }),
            MCUCR if value & MCUCR_IVSEL != 0 => {
                Err(Fault::Unmodelled { what: "moving the interrupt vectors (IVSEL)" })
            }
            _ => Ok(()),
        }
    }

    /// Let the chip do something at `cycle`, then have the simulation make
    /// the changes it asked for.
    fn act<T>(
        &mut self,
        sim: &mut Sim,
        me: DeviceId,
        cycle: u64,
        action: impl FnOnce(&mut Chip, &mut Cx) -> Result<T, Fault>,
    ) -> Result<T, Fault> {
        let mut effects = std::mem::take(&mut self.effects);
        let result = {
            let mut cx = Cx { cycle, nets: sim.nets(), clock: sim.clock(self.clock), effects: &mut effects };
            let result = action(self, &mut cx);
            self.refresh(cycle, &mut cx);
            result
        };
        sim.apply(&mut effects);
        self.effects = effects;
        sim.set_wake(me, self.wake_edge());
        result
    }
}

impl Wakeable for Chip {
    fn wake(&mut self, reason: Reason, cx: &mut DeviceCx) {
        let clock = self.clock.of(cx.clocks);
        let cycle = clock.edge_at_or_after(cx.time);
        let mut cx = Cx { cycle, nets: cx.nets, clock, effects: cx.effects };
        match reason {
            Reason::Edge => self.usart.run(&mut cx),
            Reason::Net(net) if net == self.rxd => self.usart.rx_changed(&mut cx),
            // Whatever happened, the peripherals are looked at below.
            Reason::Net(_) | Reason::Tasks => {}
        }
        self.refresh(cycle, &mut cx);
    }

    fn next_wake(&mut self, _: &[Clock], _: Time) -> Option<(ClockId, u64)> {
        self.wake_edge()
    }
}

/// What the CPU core sees of the chip while it executes: every access to an
/// I/O register happens in the simulation as it is at that cycle.
struct BusAccess<'a> {
    chip: &'a mut Chip,
    sim: &'a mut Sim,
    me: DeviceId,
}

impl BusAccess<'_> {
    /// Access the chip's I/O at `cycle`. Everything due by then happens
    /// first, and everything the access sets off at that instant happens
    /// before the instruction carries on.
    fn io<T>(
        &mut self,
        cycle: u64,
        action: impl FnOnce(&mut Chip, &mut Cx) -> Result<T, Fault>,
    ) -> Result<T, Fault> {
        let time = self.sim.clock(self.chip.clock).time_of_edge(cycle);
        self.sim.settle(time, Some((self.me, &mut *self.chip)))?;
        let result = self.chip.act(self.sim, self.me, cycle, action)?;
        // A pin the chip just changed may be one a peripheral watches.
        self.sim.settle(time, Some((self.me, &mut *self.chip)))?;
        self.chip.touched_io = true;
        Ok(result)
    }
}

impl Bus for BusAccess<'_> {
    fn fetch(&mut self, word_addr: u32) -> Result<u16, Fault> {
        self.chip.mem.flash_word(word_addr).ok_or(Fault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16, cycle: Cycles) -> Result<u8, Fault> {
        if addr >= RAM_START {
            return Memory::check(addr).map(|index| self.chip.mem.data[index]);
        }
        let cycle = self.chip.instruction_start + u64::from(cycle);
        self.io(cycle, |chip, cx| Ok(chip.read_io(addr, cx)))
    }

    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), Fault> {
        if addr >= RAM_START {
            return Memory::check(addr).map(|index| self.chip.mem.data[index] = value);
        }
        // The write takes effect at the edge that ends its cycle. Events at
        // that same edge still see the old value.
        let edge = self.chip.instruction_start + u64::from(cycle) + 1;
        self.io(edge, |chip, cx| chip.write_io(addr, value, cx))
    }

    fn write_bit(&mut self, addr: u16, bit: u8, value: bool, cycle: Cycles) -> Result<(), Fault> {
        let edge = self.chip.instruction_start + u64::from(cycle) + 1;
        self.io(edge, |chip, cx| chip.write_bit_io(addr, bit, value, cx))
    }

    fn sleep(&mut self) -> Result<bool, Fault> {
        if self.chip.smcr & SMCR_SE == 0 {
            return Ok(false);
        }
        if self.chip.smcr & SMCR_MODE != 0 {
            // The deeper modes stop clocks that the timers run from.
            return Err(Fault::Unmodelled { what: "sleep modes other than idle" });
        }
        Ok(true)
    }
}

/// An ATmega328P: a device in a [`Sim`].
pub struct Mcu {
    pub cpu: Cpu,
    pub chip: Chip,
    /// CPU clock cycles since reset.
    pub cycles: u64,
    /// While blocked: the CPU is in a loop of this many cycles that changes
    /// nothing, so it may only skip time in multiples of it. 1 when asleep.
    idle_period: u64,
}

impl Mcu {
    /// Add a chip to a simulation, with a clock source of `source_hz`, and
    /// one net per port pin, named like `PB5`.
    ///
    /// The clock prescaler starts at a division by 1, as it does when the
    /// CKDIV8 fuse is not programmed.
    pub fn add_to(sim: &mut Sim, source_hz: u64, usart_kind: UsartKind) -> Id<Mcu> {
        let clock = sim.add_clock(source_hz);
        let nets = sim.nets_mut();
        let ports = [
            Port::new(nets, 'B', 0x23, 0xFF),
            Port::new(nets, 'C', 0x26, 0x7F), // PC6 is the reset pin; there is no PC7
            Port::new(nets, 'D', 0x29, 0xFF),
        ];
        let txd = nets.add_driver(ports[PORT_D].net(TXD_BIT));
        let rxd = ports[PORT_D].net(RXD_BIT);
        let id = sim.add_with(|sim, me| Self::build(sim, me, clock, source_hz, usart_kind, ports, txd, rxd));
        sim.watch(rxd, id.device());
        id
    }

    #[allow(clippy::too_many_arguments)]
    fn build(
        sim: &mut Sim,
        me: DeviceId,
        clock: ClockId,
        source_hz: u64,
        usart_kind: UsartKind,
        ports: [Port; 3],
        txd: DriverId,
        rxd: NetId,
    ) -> Mcu {
        let usart: Box<dyn Usart> = match usart_kind {
            UsartKind::StateMachine => Box::new(StateMachineUsart::new(txd, rxd)),
            UsartKind::Async => Box::new(AsyncUsart::new(sim, me, clock, txd, rxd)),
        };
        let chip = Chip {
            mem: Memory::new(),
            timer0: Timer0::new(),
            ports,
            usart,
            rxd,
            clock,
            source_hz,
            clkps: 0,
            clkpce_until: None,
            wake_at: None,
            interrupts: 0,
            smcr: 0,
            instruction_start: 0,
            touched_io: false,
            effects: Vec::new(),
        };
        let config = Config { pc_mask: FLASH_WORDS as u32 - 1, sp_reset: RAM_END };
        Mcu { cpu: Cpu::new(config), chip, cycles: 0, idle_period: 1 }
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

    /// The CPU clock.
    pub fn clock(&self) -> ClockId {
        self.chip.clock
    }

    /// Do the next thing: enter an interrupt handler, or execute one
    /// instruction. Everything due at the current cycle has happened.
    fn advance(&mut self, sim: &mut Sim, me: DeviceId) -> Result<Activity, Fault> {
        if self.chip.interrupts != 0 && self.cpu.can_interrupt() {
            let vector = self.chip.interrupts.trailing_zeros();
            if self.cpu.sleeping {
                self.cycles += WAKE_UP_CYCLES;
            }
            self.chip.instruction_start = self.cycles;
            let cycles = self.cpu.interrupt(&mut BusAccess { chip: &mut self.chip, sim, me }, vector * 2)?;
            self.cycles += u64::from(cycles);
            // The CPU has entered the handler.
            self.chip.act(sim, me, self.cycles, |chip, _| {
                chip.timer0.acknowledge(vector);
                chip.usart.acknowledge(vector);
                Ok(())
            })?;
            self.chip.touched_io = true;
            return Ok(Activity::Running);
        }

        if self.cpu.sleeping {
            return Ok(self.blocked(1));
        }

        let (pc, sp, start) = (self.cpu.pc, self.cpu.sp, self.cycles);
        self.chip.instruction_start = start;
        let cycles = self.cpu.step(&mut BusAccess { chip: &mut self.chip, sim, me })?;
        self.cycles += u64::from(cycles);

        // An instruction that jumps to itself changes nothing, so its
        // repetitions can be skipped, as long as the skipping stops at a
        // point where the instruction would have ended anyway.
        if self.cpu.pc == pc && self.cpu.sp == sp && !self.cpu.sleeping {
            return Ok(self.blocked(self.cycles - start));
        }
        Ok(Activity::Running)
    }

    /// The CPU is asleep or going round a loop of `period` cycles that
    /// changes nothing. It is blocked unless an interrupt is about to end
    /// that.
    fn blocked(&mut self, period: u64) -> Activity {
        if self.chip.interrupts != 0 && self.cpu.flag(flag::I) {
            return Activity::Running;
        }
        self.idle_period = period;
        Activity::Blocked
    }
}

impl Wakeable for Mcu {
    fn wake(&mut self, reason: Reason, cx: &mut DeviceCx) {
        self.chip.wake(reason, cx);
    }

    fn next_wake(&mut self, _: &[Clock], _: Time) -> Option<(ClockId, u64)> {
        self.chip.wake_edge()
    }
}

impl Device for Mcu {
    fn local_time(&self, clocks: &[Clock]) -> Option<Time> {
        Some(self.chip.clock.of(clocks).time_of_edge(self.cycles))
    }

    fn step(&mut self, sim: &mut Sim, me: DeviceId) -> Result<Activity, Fault> {
        self.advance(sim, me)
    }

    fn execute(&mut self, sim: &mut Sim, me: DeviceId, limit: Time) -> Result<Activity, Fault> {
        // Until the CPU touches an I/O register, nothing outside it can
        // change, so neither can the limit, in cycles.
        let limit = sim.clock(self.chip.clock).edge_at_or_after(limit);
        self.chip.touched_io = false;
        loop {
            if self.advance(sim, me)? == Activity::Blocked {
                return Ok(Activity::Blocked);
            }
            if self.chip.touched_io || self.cycles >= limit {
                return Ok(Activity::Running);
            }
        }
    }

    fn idle_until(&mut self, clocks: &[Clock], until: Time) {
        let target = self.chip.clock.of(clocks).edge_at_or_after(until);
        if target > self.cycles {
            self.cycles += (target - self.cycles).div_ceil(self.idle_period) * self.idle_period;
        }
    }
}

/// A simulation with a single chip in it and nothing connected to its pins
/// except what a test attaches. For anything more, build a [`Sim`].
///
/// The chip's fields and methods are available on this directly.
pub struct Standalone {
    pub sim: Sim,
    pub id: Id<Mcu>,
}

impl Standalone {
    /// A chip whose clock source runs at `source_hz`.
    pub fn new(source_hz: u64) -> Self {
        Self::with_usart(source_hz, UsartKind::StateMachine)
    }

    pub fn with_usart(source_hz: u64, usart_kind: UsartKind) -> Self {
        let mut sim = Sim::new();
        let id = Mcu::add_to(&mut sim, source_hz, usart_kind);
        Standalone { sim, id }
    }

    pub fn nets(&self) -> &Nets {
        self.sim.nets()
    }

    pub fn nets_mut(&mut self) -> &mut Nets {
        self.sim.nets_mut()
    }

    /// The time the CPU has reached.
    pub fn now(&self) -> Time {
        self.time_of_cycle(self.cycles)
    }

    /// The time at which the given CPU cycle starts. For a cycle in the
    /// future this assumes that the clock frequency stays as it is.
    pub fn time_of_cycle(&self, cycle: u64) -> Time {
        self.sim.clock(self.clock()).time_of_edge(cycle)
    }

    /// Change a driver now.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.sim.drive(driver, drive);
    }

    /// Change a driver at a future time. This is how a test puts a waveform
    /// on a net with exact timing.
    pub fn schedule_drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        self.sim.schedule_drive(driver, drive, time);
    }

    /// Do the next thing: enter an interrupt handler, or execute one
    /// instruction. A CPU with nothing to execute skips to the next event,
    /// if there is one.
    pub fn step(&mut self) -> Result<(), Fault> {
        self.sim.step(self.id.device())
    }

    /// Run until nothing more can happen or `max_cycles` more cycles have
    /// passed. The last instruction may run a few cycles past the limit.
    pub fn run(&mut self, max_cycles: u64) -> Result<Stop, Fault> {
        self.run_until(self.time_of_cycle(self.cycles.saturating_add(max_cycles)))
    }

    /// Run until nothing more can happen or the given time is reached.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        self.sim.run_until(deadline)
    }
}

impl Deref for Standalone {
    type Target = Mcu;

    fn deref(&self) -> &Mcu {
        self.sim.get(self.id)
    }
}

impl DerefMut for Standalone {
    fn deref_mut(&mut self) -> &mut Mcu {
        self.sim.get_mut(self.id)
    }
}
