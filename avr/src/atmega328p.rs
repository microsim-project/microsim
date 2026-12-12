//! ATmega328P: memory map, interrupts and the top-level machine.
//!
//! Modelled peripherals: the three I/O ports, Timer/Counter0, USART0, the
//! general purpose I/O registers, and the system registers for sleep, MCU
//! control and the clock prescaler. An access to any other I/O register is
//! a fault that names the register: a register without a model that acted
//! as plain memory could make broken firmware look like it works.
//!
//! The chip is a device in a [`Sim`]. It owns its clock and its
//! peripherals, polls them, and turns the clock cycles they wait for into
//! times for the simulation. Peripherals read the nets and change their own
//! registers; what they want changed outside the chip (pin drivers) they
//! ask for as effects, which the simulation applies after they have run.

use std::ops::{Deref, DerefMut};

use super::cpu::{Config, Cpu, flag};
use super::gpio::Port;
use super::gpior::Gpior;
use super::registers;
use super::system::System;
use super::timer0::Timer0;
use super::usart::{self, Usart0};
use super::{Bus, Cycles, Fault};
use microsim_core::peripheral::{AddressMap, BusCx, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{Drive, DriverId, NetId, Nets};
use microsim_core::sim::{
    Activity, Clock, Device, DeviceCx, DeviceId, Effect, Id, Pollable, Sim, Time,
};
use microsim_loader::{LoadError, Segment};

pub use microsim_core::sim::Stop;

/// Flash size in 16-bit words (32 KiB).
pub const FLASH_WORDS: usize = 0x4000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x08FF;

/// Extra cycles between an interrupt and its handler when it wakes the CPU.
const WAKE_UP_CYCLES: u64 = 4;

/// Flash and SRAM.
pub struct Memory {
    flash: Vec<u16>,
    /// Data memory by address. Below SRAM it is unused: the CPU registers
    /// are the core's, and the I/O registers belong to the peripherals.
    data: Vec<u8>,
}

impl Memory {
    fn new() -> Self {
        Memory {
            // Erased flash reads as all ones.
            flash: vec![0xFFFF; FLASH_WORDS],
            data: vec![0; usize::from(RAM_END) + 1],
        }
    }

    /// Read SRAM without side effects, for tests and debuggers.
    pub fn peek(&self, addr: u16) -> Option<u8> {
        (addr >= RAM_START).then(|| self.data.get(usize::from(addr)).copied()).flatten()
    }

    /// Read one word of flash.
    pub fn flash_word(&self, word_addr: u32) -> Option<u16> {
        self.flash.get(word_addr as usize).copied()
    }

    fn check(addr: u16) -> Result<usize, Fault> {
        if addr <= RAM_END {
            Ok(usize::from(addr))
        } else {
            Err(Fault::BadDataAddress { addr: u32::from(addr) })
        }
    }
}

const RXD_BIT: u8 = 0;
const TXD_BIT: u8 = 1;

/// One access by the CPU to an I/O register, or the CPU entering an
/// interrupt handler.
enum IoAccess {
    Read(u16),
    Write(u16, u8),
    WriteBit(u16, u8, bool),
    Acknowledge(u32),
}

/// The peripherals, and what the chip keeps track of about them.
pub struct Io {
    pub peripherals: Peripherals,
    map: AddressMap,
    /// For each peripheral, the cycle it asked to be polled at.
    wakes: Vec<Option<u64>>,
    /// The cycle of the last poll, and the interrupt requests at that cycle
    /// and from the next one on. A flag raised at one edge requests its
    /// interrupt from the next.
    lines: (u64, u32, u32),
    /// Nets the simulation already tells the chip about.
    watched: Vec<NetId>,
    timer0: PeripheralId,
    usart: PeripheralId,
    port_d: PeripheralId,
    system: PeripheralId,
    /// Unmodelled I/O registers as plain memory, by data-space address
    /// from 0x20, for comparing against simulators that model them that
    /// way. `None`, the default, makes them faults.
    plain_io: Option<Vec<u8>>,
}

impl Io {
    /// Poll every peripheral at `cx.cycle`. Polling one that has nothing to
    /// do is harmless, and simpler than working out which ones do.
    /// `watch` collects nets the simulation has to start telling the chip
    /// about.
    fn poll_all(&mut self, cx: &mut BusCx, watch: &mut Vec<NetId>) {
        for id in self.peripherals.ids() {
            self.peripherals.get_mut(id).poll(cx);
            let (wake, nets) = cx.take_requests();
            self.wakes[id.index()] = wake;
            for net in nets {
                if !self.watched.contains(&net) {
                    self.watched.push(net);
                    watch.push(net);
                }
            }
        }

        // The USART takes its pins over from the port while enabled.
        let (tx, rx) = self
            .peripherals
            .typed::<Usart0>(self.usart)
            .regs(|regs| (regs.tx_enabled(), regs.rx_enabled()));
        let port_d = self.peripherals.typed_mut::<Port>(self.port_d);
        port_d.set_overrides(u8::from(tx) << TXD_BIT, u8::from(rx) << RXD_BIT, cx);

        let lines = |cycle| {
            self.peripherals
                .ids()
                .fold(0, |lines, id| lines | self.peripherals.get(id).interrupts(cycle))
        };
        self.lines = (cx.cycle, lines(cx.cycle), lines(cx.cycle + 1));
    }

    /// Interrupt requests visible at the instruction boundary at `cycle`.
    pub fn interrupts(&self, cycle: u64) -> u32 {
        let (polled, now, next) = self.lines;
        if cycle <= polled { now } else { next }
    }

    /// The next cycle at which a peripheral has something to do, or an
    /// interrupt request becomes visible.
    fn wake(&self) -> Option<u64> {
        let (polled, now, next) = self.lines;
        let lines = (now != next).then_some(polled + 1);
        self.wakes.iter().copied().chain([lines]).flatten().min()
    }

    fn system(&mut self) -> &mut System {
        self.peripherals.typed_mut(self.system)
    }

    fn access(&mut self, access: IoAccess, cx: &mut BusCx) -> Result<u8, Fault> {
        let addr = match access {
            IoAccess::Read(addr) | IoAccess::Write(addr, _) | IoAccess::WriteBit(addr, _, _) => {
                addr
            }
            IoAccess::Acknowledge(vector) => {
                for id in self.peripherals.ids() {
                    self.peripherals.get_mut(id).acknowledge(vector);
                }
                return Ok(0);
            }
        };
        if let Some(id) = self.map.find(u32::from(addr)) {
            let peripheral = self.peripherals.get_mut(id);
            let addr = u32::from(addr);
            return match access {
                IoAccess::Read(_) => peripheral.read(addr, Size::Byte, cx).map(|value| value as u8),
                IoAccess::Write(_, value) => {
                    peripheral.write(addr, Size::Byte, u32::from(value), cx).map(|()| 0)
                }
                IoAccess::WriteBit(_, bit, value) => {
                    peripheral.write_bit(addr, bit, value, cx).map(|()| 0)
                }
                IoAccess::Acknowledge(_) => unreachable!("handled above"),
            };
        }

        if let Some(plain) = &mut self.plain_io {
            let byte = &mut plain[usize::from(addr - 0x20)];
            match access {
                IoAccess::Read(_) => return Ok(*byte),
                IoAccess::Write(_, value) => *byte = value,
                IoAccess::WriteBit(_, bit, value) => {
                    *byte = if value { *byte | 1 << bit } else { *byte & !(1 << bit) };
                }
                IoAccess::Acknowledge(_) => unreachable!("handled above"),
            }
            return Ok(0);
        }
        Err(Fault::Unmodelled { what: registers::name(addr).unwrap_or("a reserved I/O register") })
    }
}

/// Everything on the chip except the CPU core.
pub struct Chip {
    pub mem: Memory,
    pub io: Io,
    /// The CPU clock, which is also what the peripherals count.
    clock: Clock,
    /// Cycle at which the instruction being executed started.
    instruction_start: u64,
    /// The instruction being executed accessed an I/O register, so what the
    /// simulation has pending may have changed.
    touched_io: bool,
    /// Kept between uses to avoid allocating.
    effects: Vec<Effect>,
    watch: Vec<NetId>,
}

impl Chip {
    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    pub fn timer0(&mut self) -> &mut Timer0 {
        self.io.peripherals.typed_mut(self.io.timer0)
    }

    fn wake_time(&self) -> Option<Time> {
        self.io.wake().map(|cycle| self.clock.time_of_edge(cycle))
    }

    /// Make an I/O access at `cycle`, then poll the peripherals and have
    /// the simulation make the changes they asked for.
    fn access(
        &mut self,
        sim: &mut Sim,
        me: DeviceId,
        cycle: u64,
        access: IoAccess,
    ) -> Result<u8, Fault> {
        let mut effects = std::mem::take(&mut self.effects);
        let mut watch = std::mem::take(&mut self.watch);
        let result = {
            let mut cx = BusCx::new(cycle, sim.nets(), &self.clock, &mut effects);
            let result = self.io.access(access, &mut cx);
            self.io.poll_all(&mut cx, &mut watch);
            result
        };
        if let Some((from_edge, hz)) = self.io.system().take_new_frequency() {
            // Everything the peripherals wait for is in cycles, so moving
            // the chip's wake-up below is all it takes.
            self.clock.set_frequency(from_edge, hz);
        }
        for net in watch.drain(..) {
            sim.watch(net, me);
        }
        sim.apply(&mut effects);
        self.effects = effects;
        self.watch = watch;
        sim.set_wake(me, self.wake_time());
        result
    }
}

impl Pollable for Chip {
    fn poll(&mut self, cx: &mut DeviceCx) {
        let cycle = self.clock.edge_at_or_after(cx.time);
        let mut watch = std::mem::take(&mut self.watch);
        self.io.poll_all(&mut BusCx::new(cycle, cx.nets, &self.clock, cx.effects), &mut watch);
        for net in watch.drain(..) {
            cx.watch(net);
        }
        self.watch = watch;
        if let Some(time) = self.wake_time() {
            cx.wake_at(time);
        }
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
    fn io(&mut self, cycle: u64, access: IoAccess) -> Result<u8, Fault> {
        let time = self.chip.clock.time_of_edge(cycle);
        self.sim.settle(time, Some((self.me, &mut *self.chip)))?;
        let result = self.chip.access(self.sim, self.me, cycle, access)?;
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
        self.io(cycle, IoAccess::Read(addr))
    }

    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), Fault> {
        if addr >= RAM_START {
            return Memory::check(addr).map(|index| self.chip.mem.data[index] = value);
        }
        // The write takes effect at the edge that ends its cycle. Events at
        // that same edge still see the old value.
        let edge = self.chip.instruction_start + u64::from(cycle) + 1;
        self.io(edge, IoAccess::Write(addr, value)).map(|_| ())
    }

    fn write_bit(&mut self, addr: u16, bit: u8, value: bool, cycle: Cycles) -> Result<(), Fault> {
        let edge = self.chip.instruction_start + u64::from(cycle) + 1;
        self.io(edge, IoAccess::WriteBit(addr, bit, value)).map(|_| ())
    }

    fn sleep(&mut self) -> Result<bool, Fault> {
        self.chip.io.system().sleep()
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
    /// The port pins, B to D.
    ports: [[NetId; 8]; 3],
}

impl Mcu {
    /// Add a chip to a simulation, with a clock source of `source_hz`, and
    /// one net per port pin, named like `PB5`.
    ///
    /// The clock prescaler starts at a division by 1, as it does when the
    /// CKDIV8 fuse is not programmed.
    pub fn add_to(sim: &mut Sim, source_hz: u64) -> Id<Mcu> {
        let nets = sim.nets_mut();
        let mut ports = [
            Port::new(nets, 'B', 0x23, 0xFF),
            Port::new(nets, 'C', 0x26, 0x7F), // PC6 is the reset pin; there is no PC7
            Port::new(nets, 'D', 0x29, 0xFF),
        ];
        let pins = [0, 1, 2].map(|port| std::array::from_fn(|bit| ports[port].net(bit as u8)));
        let txd = nets.add_driver(pins[2][usize::from(TXD_BIT)]);
        ports[2].add_chip_driver(TXD_BIT);
        let rxd = pins[2][usize::from(RXD_BIT)];

        let mut peripherals = Peripherals::new();
        let mut map = AddressMap::new();
        let mut claim = |ranges: &[(u16, u16)], id| {
            for &(first, last) in ranges {
                map.claim(u32::from(first), u32::from(last), id);
            }
        };
        let [port_b, port_c, port_d] = ports;
        for (name, port) in [("PORTB", port_b), ("PORTC", port_c)] {
            let range = port.range();
            let id = peripherals.push(name, port);
            claim(&[range], id);
        }
        // The USART takes over pins of port D, so the chip keeps its id.
        let range = port_d.range();
        let port_d_id = peripherals.push("PORTD", port_d);
        claim(&[range], port_d_id);
        let timer0 = peripherals.push("TC0", Timer0::new());
        claim(&Timer0::RANGES, timer0);
        let usart = peripherals.push("USART0", usart::usart0(txd, rxd));
        claim(&usart::RANGES, usart);
        let system = peripherals.push("SYSTEM", System::new(source_hz));
        claim(&System::RANGES, system);
        let gpior = peripherals.push("GPIOR", Gpior::default());
        claim(&Gpior::RANGES, gpior);

        let io = Io {
            wakes: vec![None; peripherals.len()],
            peripherals,
            map,
            lines: (0, 0, 0),
            watched: Vec::new(),
            timer0,
            usart,
            port_d: port_d_id,
            system,
            plain_io: None,
        };
        let chip = Chip {
            mem: Memory::new(),
            io,
            clock: Clock::new(source_hz),
            instruction_start: 0,
            touched_io: false,
            effects: Vec::new(),
            watch: Vec::new(),
        };
        let config = Config { pc_mask: FLASH_WORDS as u32 - 1, sp_reset: RAM_END };
        sim.add(Mcu { cpu: Cpu::new(config), chip, cycles: 0, idle_period: 1, ports: pins })
    }

    /// Let I/O registers without a model, reserved ones included, act as
    /// plain memory instead of faulting. Only for comparing against a
    /// simulator that does the same: firmware that relies on this would
    /// work here and not on the chip.
    pub fn unmodelled_io_as_memory(&mut self) {
        self.chip.io.plain_io = Some(vec![0; usize::from(RAM_START - 0x20)]);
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

    /// Load a firmware image, as returned by the functions in
    /// [`microsim_loader`], and reset the core, as at power-on.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            self.load_flash(segment.addr, &segment.data)?;
        }
        self.cpu.reset();
        Ok(())
    }

    /// The net of a port pin, by name: `"PB5"`, `"PD2"`.
    pub fn pin(&self, name: &str) -> Option<NetId> {
        let &[b'P', letter @ b'B'..=b'D', bit @ b'0'..=b'7'] = name.as_bytes() else {
            return None;
        };
        Some(self.ports[usize::from(letter - b'B')][usize::from(bit - b'0')])
    }

    /// Do the next thing: enter an interrupt handler, or execute one
    /// instruction. Everything due at the current cycle has happened.
    fn advance(&mut self, sim: &mut Sim, me: DeviceId) -> Result<Activity, Fault> {
        let interrupts = self.chip.io.interrupts(self.cycles);
        if interrupts != 0 && self.cpu.can_interrupt() {
            let vector = interrupts.trailing_zeros();
            if self.cpu.sleeping {
                self.cycles += WAKE_UP_CYCLES;
            }
            self.chip.instruction_start = self.cycles;
            let cycles =
                self.cpu.interrupt(&mut BusAccess { chip: &mut self.chip, sim, me }, vector * 2)?;
            self.cycles += u64::from(cycles);
            // The CPU has entered the handler.
            self.chip.access(sim, me, self.cycles, IoAccess::Acknowledge(vector))?;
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
        if self.chip.io.interrupts(self.cycles) != 0 && self.cpu.flag(flag::I) {
            return Activity::Running;
        }
        self.idle_period = period;
        Activity::Blocked
    }
}

impl Pollable for Mcu {
    fn poll(&mut self, cx: &mut DeviceCx) {
        self.chip.poll(cx);
    }
}

impl Device for Mcu {
    fn local_time(&self) -> Option<Time> {
        Some(self.chip.clock.time_of_edge(self.cycles))
    }

    fn step(&mut self, sim: &mut Sim, me: DeviceId) -> Result<Activity, Fault> {
        self.advance(sim, me)
    }

    fn execute(&mut self, sim: &mut Sim, me: DeviceId, limit: Time) -> Result<Activity, Fault> {
        // Until the CPU touches an I/O register, nothing outside it can
        // change, so neither can the limit, in cycles.
        let limit = self.chip.clock.edge_at_or_after(limit);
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

    fn idle_until(&mut self, until: Time) {
        let target = self.chip.clock.edge_at_or_after(until);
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
        let mut sim = Sim::new();
        let id = Mcu::add_to(&mut sim, source_hz);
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
        self.chip.clock().time_of_edge(cycle)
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
