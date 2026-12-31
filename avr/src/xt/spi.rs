//! The SPI. DS40002204A chapter 25.
//!
//! # Pins
//!
//! DIR makes MOSI and SCK of a master and MISO of a slave outputs. The others
//! are inputs whatever it says, and so is MISO while SS deselects the slave
//! (tables 25-1 and 25-3). Before the first byte MOSI and MISO are low, as the
//! shift register is empty.
//!
//! # Master
//!
//! A byte takes 8 periods of SCK, whose prescaler starts with it: MOSI has the
//! first bit at the start, and the first edge of SCK is half a period later. In
//! normal mode it starts with the write of DATA, and IF is set 2 cycles after
//! its end. In buffer mode it starts a cycle after the write, or a cycle after
//! the end of the byte before it. So it is in Microchip's simulator, which does
//! not show the pins.
//!
//! # Slave
//!
//! SCK clocks the shift register, and MISO follows it at the next edge of the
//! clock. A byte ends with the sixteenth edge of SCK, and its flags are set
//! after two more cycles, which the synchroniser takes. SCK that is high or low
//! for less than two cycles is a finding (section 25.3.2.2).
//!
//! # Flags
//!
//! At the end of a byte in buffer mode DREIF is set, RXCIF a cycle later and
//! TXCIF one after that (section 25.3.2.2.2). In the simulator the last two
//! come the other way round, two cycles apart. Two bytes wait in the receive
//! buffer and a third in the shift register, which the start of the next loses
//! with BUFOVF (section 25.5.5).
//!
//! In normal mode a one that is written to IF clears it, as in the simulator.
//! The datasheet has INTFLAGS as writable, but does not say so.
//!
//! # Not modelled
//!
//! These fault: a write of DATA with the SPI disabled, or during a master's
//! byte in normal mode, which corrupts it, a change of the settings during a
//! byte, SS pulled low during a master's byte, a slave's byte that starts with
//! SCK away from its idle level, a write of a one to RXCIF while there are
//! bytes to read, and a sleep mode that stops the clock while the SPI is at
//! work.
// TODO: measure on an ATtiny1614 what MOSI has between bytes, when the first
// edge of SCK follows the write of DATA, and when the flags of a slave are set.

use std::collections::VecDeque;
use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::description::ModelledRegister;
use super::pins::{Drives, Input, Output, Pin, Shared};

const CTRLA: u32 = 0x00;
const CTRLB: u32 = 0x01;
const INTCTRL: u32 = 0x02;
const INTFLAGS: u32 = 0x03;
const DATA: u32 = 0x04;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 25.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("CTRLB", CTRLB),
    zeroed("INTCTRL", INTCTRL),
    zeroed("INTFLAGS", INTFLAGS),
    zeroed("DATA", DATA),
];

/// The bits of CTRLA. Section 25.5.1.
const DORD: u8 = 1 << 6;
const MASTER: u8 = 1 << 5;
const CLK2X: u8 = 1 << 4;
const PRESC: u8 = 0b11 << 1;
const ENABLE: u8 = 1 << 0;

/// The bits of CTRLB. Section 25.5.2. MODE has the polarity and the phase.
const BUFEN: u8 = 1 << 7;
const BUFWR: u8 = 1 << 6;
const SSD: u8 = 1 << 2;
const POLARITY: u8 = 1 << 1;
const PHASE: u8 = 1 << 0;

/// The bits of INTCTRL, which has the enable bits of buffer mode's flags at
/// the places of those. Section 25.5.3.
const IE: u8 = 1 << 0;
const BUFFER_ENABLES: u8 = RXCIF | TXCIF | DREIF | SSIF;

/// The flags of normal mode. Section 25.5.4.
const IF: u8 = 1 << 7;
const WRCOL: u8 = 1 << 6;

/// The flags of buffer mode. Section 25.5.5.
const RXCIF: u8 = 1 << 7;
const TXCIF: u8 = 1 << 6;
const DREIF: u8 = 1 << 5;
const SSIF: u8 = 1 << 4;
const BUFOVF: u8 = 1 << 0;

/// The edges of SCK in a byte.
const EDGES: u8 = 16;
/// The bytes that the receive buffer has.
const BUFFERED: usize = 2;
/// The cycles that the end of a slave's byte takes through the synchroniser.
const SYNCHRONISER_CYCLES: u64 = 2;

/// What the SPI names itself as in findings.
const BY: &str = "the SPI";

/// The SPI's signals.
#[derive(Clone, Debug)]
pub struct Wires {
    pub sck: Output,
    pub sck_in: Input,
    pub mosi: Output,
    pub mosi_in: Input,
    pub miso: Output,
    pub miso_in: Input,
    pub ss: Output,
    pub ss_in: Input,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Role {
    Off,
    Master,
    Slave,
}

/// Something that comes some cycles after its cause.
#[derive(Clone, Copy, Debug)]
enum Due {
    /// The byte that waits in the transmit buffer goes to the shift register.
    Load,
    /// A flag is set.
    Flag(u8),
    /// A byte has come in.
    Receive(u8),
}

/// What a slave has of SCK.
#[derive(Clone, Copy, Debug, Default)]
struct Clocked {
    /// The edges of the byte under way: 0 between bytes.
    edges: u8,
    /// The bits that have come in.
    bits: u8,
    /// The time up to which it has taken the edges, the level after that, and
    /// when the last was.
    seen: Time,
    high: bool,
    last: Option<Time>,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    irq: u32,
    wires: Wires,
    ctrla: u8,
    ctrlb: u8,
    intctrl: u8,
    /// The flags that are set, but for RXCIF and DREIF of buffer mode.
    flags: u8,
    /// The cycle in which the interrupt was last requested anew.
    raised: u64,
    /// The flags of normal mode that a read of INTFLAGS found: an access of
    /// DATA clears them.
    seen: u8,
    shift: u8,
    /// The shift register has a byte that is still to be sent, in buffer mode.
    is_loaded: bool,
    /// The transmit buffer.
    waiting: Option<u8>,
    /// What DATA reads: the receive buffer, and the byte that was last read.
    received: VecDeque<u8>,
    last_read: u8,
    /// The byte that waits in the shift register.
    late: Option<u8>,
    due: VecDeque<(u64, Due)>,
    /// The cycle in which the master's byte starts, while there is one.
    started: Option<u64>,
    clocked: Clocked,
    /// What the slave has on MISO.
    miso: bool,
    /// Whether SS selected the slave, when it was last looked at.
    is_selected: bool,
    asleep: bool,
}

pub type Spi = Async<Regs>;

/// The SPI at `base`, requesting the interrupt `irq`.
pub fn new(base: u16, irq: u32, wires: Wires) -> Spi {
    let regs = Regs {
        base: base.into(),
        irq,
        wires,
        ctrla: 0,
        ctrlb: 0,
        intctrl: 0,
        flags: 0,
        raised: 0,
        seen: 0,
        shift: 0,
        is_loaded: false,
        waiting: None,
        received: VecDeque::new(),
        last_read: 0,
        late: None,
        due: VecDeque::new(),
        started: None,
        clocked: Clocked::default(),
        miso: false,
        is_selected: false,
        asleep: false,
    };
    Async::new(regs, behaviour)
}

async fn behaviour(cx: Cx<Regs>) {
    let nets: Vec<NetId> = cx.regs(|regs| {
        let Wires { sck_in, ss_in, .. } = &regs.wires;
        sck_in.nets().chain(ss_in.nets()).collect()
    });
    loop {
        cx.access(Regs::catch_up);
        if let Some(start) = cx.regs(|regs| regs.started) {
            byte_transfer(&cx, &nets, start).await;
            continue;
        }
        wait(&cx, &nets, None).await;
    }
}

/// Wait for something to do, at the latest until `cycle`.
async fn wait(cx: &Cx<Regs>, nets: &[NetId], cycle: Option<u64>) {
    let mut waits: Vec<Wait<_>> = vec![cx.written()];
    waits.extend(nets.iter().map(|&net| cx.changed(net)));
    let due = cx.regs(|regs| regs.due.front().map(|&(at, _)| at));
    waits.extend(due.into_iter().chain(cycle).map(|at| cx.until(at)));
    first(waits).await;
}

/// Shift a master's byte that starts in the cycle `start`.
async fn byte_transfer(cx: &Cx<Regs>, nets: &[NetId], start: u64) {
    let mut received = 0;
    let half = cx.regs(|regs| regs.half_period());
    // The start, the edges, and the end a cycle later.
    for step in 0..=EDGES + 1 {
        let at = start + half * u64::from(step.min(EDGES)) + u64::from(step > EDGES);
        while cx.now() < at {
            wait(cx, nets, Some(at)).await;
            if cx.access(|regs, bus| regs.is_interrupted(start, bus)) {
                return;
            }
        }
        cx.access(|regs, bus| match step {
            0 => regs.first_bit_put(bus),
            1..=EDGES => regs.master_edge(step - 1, &mut received, bus),
            _ => regs.master_end(received, bus),
        });
    }
}

impl Regs {
    fn role(&self) -> Role {
        match (self.ctrla & ENABLE != 0, self.ctrla & MASTER != 0) {
            (false, _) => Role::Off,
            (true, true) => Role::Master,
            (true, false) => Role::Slave,
        }
    }

    fn is_buffered(&self) -> bool {
        self.ctrlb & BUFEN != 0
    }

    fn is_busy(&self) -> bool {
        self.started.is_some() || self.clocked.edges != 0
    }

    /// Half a period of the master's SCK in cycles. Section 25.5.1.
    fn half_period(&self) -> u64 {
        let period = [4, 16, 64, 128][usize::from((self.ctrla & PRESC) >> 1)];
        period >> (1 + u32::from(self.ctrla & CLK2X != 0))
    }

    /// The place of the bit that is number `index` to go.
    fn place(&self, index: u8) -> u8 {
        if self.ctrla & DORD != 0 { index } else { 7 - index }
    }

    fn bit(&self, index: u8) -> bool {
        self.shift >> self.place(index) & 1 != 0
    }

    /// Whether the level of SCK is that before and after a byte.
    fn is_idle(&self, high: bool) -> bool {
        high == (self.ctrlb & POLARITY != 0)
    }

    // The flags.

    /// What INTFLAGS reads.
    fn intflags(&self) -> u8 {
        if !self.is_buffered() {
            return self.flags & (IF | WRCOL);
        }
        self.flags & (TXCIF | SSIF | BUFOVF)
            | (if self.received.is_empty() { 0 } else { RXCIF })
            | (if self.waiting.is_none() { DREIF } else { 0 })
    }

    /// Whether an enabled flag is set.
    fn is_requesting(&self) -> bool {
        if self.is_buffered() {
            self.intflags() & self.intctrl & BUFFER_ENABLES != 0
        } else {
            self.flags & IF != 0 && self.intctrl & IE != 0
        }
    }

    /// Change something that the request may follow from, in the cycle `cycle`.
    fn change<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Regs) -> T) -> T {
        let was_requesting = self.is_requesting();
        let result = change(self);
        if !was_requesting && self.is_requesting() {
            self.raised = cycle;
        }
        result
    }

    /// Do what is due.
    fn settle(&mut self, now: u64) {
        while let Some((cycle, due)) = self.due.pop_front_if(|(cycle, _)| *cycle <= now) {
            self.change(cycle, |regs| match due {
                Due::Load => regs.load(cycle),
                Due::Flag(flag) => regs.flags |= flag,
                Due::Receive(byte) if !regs.is_buffered() => {
                    regs.last_read = byte;
                    regs.flags |= IF;
                }
                Due::Receive(byte) if regs.received.len() < BUFFERED => {
                    regs.received.push_back(byte);
                }
                Due::Receive(byte) => regs.late = Some(byte),
            });
        }
    }

    /// Take the byte in the transmit buffer to the shift register, which a
    /// master then sends from the cycle `cycle` on.
    fn load(&mut self, cycle: u64) {
        let Some(byte) = self.waiting.take() else { return };
        (self.shift, self.is_loaded) = (byte, true);
        if self.role() == Role::Master {
            self.started = Some(cycle);
            self.reception_start();
        } else {
            self.miso = self.bit(0);
        }
    }

    /// A byte starts, which one that waits in the shift register is lost to.
    fn reception_start(&mut self) {
        if self.late.take().is_some() {
            self.flags |= BUFOVF;
        }
    }

    /// The byte in the shift register has gone, and `received` has come in. The
    /// flags follow from the cycle `cycle` on.
    fn byte_end(&mut self, received: u8, cycle: u64) {
        self.shift = received;
        self.is_loaded = false;
        if !self.is_buffered() {
            self.due.push_back((cycle, Due::Receive(received)));
            return;
        }
        let is_last = self.waiting.is_none();
        self.change(cycle, |regs| regs.load(cycle));
        self.due.push_back((cycle + 1, Due::Receive(received)));
        if is_last {
            self.due.push_back((cycle + 2, Due::Flag(TXCIF)));
        }
    }

    // The pins.

    /// The pin that `input` has, or a fault.
    fn pin(input: &Input, cx: &mut BusCx) -> Option<Pin> {
        let pin = input.pin(cx.shared::<Shared>());
        pin.map_err(|fault| cx.fault(fault)).ok()
    }

    /// Whether the signal on `pin` was high just before `time`, with a finding
    /// if that is not clear.
    fn sample(pin: Pin, time: Time, cx: &mut BusCx) -> Option<bool> {
        let read = pin.before(cx.nets, time);
        let unclear = |level| Finding::unclear_input(level, pin.net, time, BY);
        if let Some(finding) = read.err().and_then(unclear) {
            cx.report(finding);
        }
        read.ok()
    }

    /// Whether SS is low now, as an input.
    fn is_ss_low(&self, cx: &mut BusCx) -> bool {
        let Some(pin) = Regs::pin(&self.wires.ss_in, cx) else { return false };
        if self.role() == Role::Master && pin.is_output {
            return false;
        }
        let read = pin.now(cx.nets);
        let unclear = |level| Finding::unclear_input(level, pin.net, cx.time(), BY);
        if let Some(finding) = read.err().and_then(unclear) {
            cx.report(finding);
        }
        read == Ok(false)
    }

    /// Take the pins as the role has them, between two bytes.
    fn pins_take(&self, cx: &mut BusCx) {
        let released = Drives::default();
        let idle = Drives::value(self.ctrlb & POLARITY != 0);
        let [sck, mosi, miso, ss] = match self.role() {
            Role::Off => [released; 4],
            Role::Master => [idle, Drives::value(false), Drives::INPUT, released],
            Role::Slave => [Drives::INPUT; 4],
        };
        self.wires.sck.drive(sck, cx);
        self.wires.mosi.drive(mosi, cx);
        self.wires.miso.drive(miso, cx);
        self.wires.ss.drive(ss, cx);
    }

    // The master.

    /// Whether the byte that started in the cycle `start` is no more. SS that
    /// is pulled low during it faults.
    fn is_interrupted(&mut self, start: u64, cx: &mut BusCx) -> bool {
        self.settle(cx.cycle);
        if self.started != Some(start) {
            return true;
        }
        if self.ctrlb & SSD == 0 && self.is_ss_low(cx) {
            self.started = None;
            cx.fault(PeripheralFault::Unmodelled {
                what: "SS pulled low during a byte of the SPI as master",
            });
            return true;
        }
        false
    }

    /// A master whose SS is an input and low becomes a slave. Section
    /// 25.3.2.1.3.
    fn ss_check(&mut self, cx: &mut BusCx) {
        if self.role() != Role::Master || self.ctrlb & SSD != 0 || !self.is_ss_low(cx) {
            return;
        }
        self.ctrla &= !MASTER;
        let flag = if self.is_buffered() { SSIF } else { IF };
        self.change(cx.cycle, |regs| regs.flags |= flag);
        self.role_take(cx);
    }

    /// With the phase clear, the first bit goes out before the first edge.
    fn first_bit_put(&mut self, cx: &mut BusCx) {
        if self.ctrlb & PHASE == 0 {
            self.wires.mosi.drive(Drives::value(self.bit(0)), cx);
        }
    }

    /// The edge of SCK that is number `edge` of the byte. Table 25-5.
    fn master_edge(&mut self, edge: u8, received: &mut u8, cx: &mut BusCx) {
        let (index, is_leading) = (edge / 2, edge.is_multiple_of(2));
        let has_phase = self.ctrlb & PHASE != 0;
        if is_leading != has_phase {
            let pin = Regs::pin(&self.wires.miso_in, cx);
            let high = pin.and_then(|pin| Regs::sample(pin, cx.time(), cx));
            *received |= u8::from(high == Some(true)) << self.place(index);
        }
        let level = is_leading != (self.ctrlb & POLARITY != 0);
        self.wires.sck.drive(Drives::value(level), cx);
        let next = if has_phase { index } else { index + 1 };
        if is_leading == has_phase && next < 8 {
            self.wires.mosi.drive(Drives::value(self.bit(next)), cx);
        }
    }

    fn master_end(&mut self, received: u8, cx: &mut BusCx) {
        self.started = None;
        let delay = u64::from(!self.is_buffered());
        self.byte_end(received, cx.cycle + delay);
    }

    // The slave.

    /// Do what is due, and take what the pins have done.
    fn catch_up(&mut self, cx: &mut BusCx) {
        self.settle(cx.cycle);
        match self.role() {
            Role::Slave if !self.asleep => self.slave_catch_up(cx),
            Role::Master if self.started.is_none() => self.ss_check(cx),
            _ => {}
        }
    }

    fn slave_catch_up(&mut self, cx: &mut BusCx) {
        let Some(sck) = Regs::pin(&self.wires.sck_in, cx) else { return };
        let Some(ss) = Regs::pin(&self.wires.ss_in, cx) else { return };
        let unseen = (Bound::Excluded(self.clocked.seen), Bound::Included(cx.time()));
        let changes = cx.nets.reading_changes_in(sck.input, unseen);
        let mut changes: Vec<(Time, Level)> =
            changes.map(|change| (change.time, change.to)).collect();
        if changes.is_empty() {
            // One that came after the last look at the same time, or by INVEN.
            let (since, level) = cx.nets.reading_stretch_at(sck.input, cx.time());
            changes.push((since, level));
        }
        for (time, level) in changes {
            if Regs::sample(ss, time, cx) == Some(false) {
                self.sck_take(sck, time, level, cx);
            } else if let Some(high) = level.bit() {
                self.clocked.high = high != sck.is_inverted;
            }
        }
        self.clocked.seen = cx.time();
        self.is_selected = self.is_ss_low(cx);
        if !self.is_selected && self.clocked.edges != 0 {
            // "Any partially received packet in the shift register will be
            // lost": section 25.3.2.2.1.
            (self.clocked.edges, self.is_loaded) = (0, false);
            self.miso = self.bit(0);
        }
        let drives = if self.is_selected { Drives::value(self.miso) } else { Drives::INPUT };
        self.wires.miso.drive(drives, cx);
    }

    /// SCK of a selected slave has changed to `level` at `time`.
    fn sck_take(&mut self, sck: Pin, time: Time, level: Level, cx: &mut BusCx) {
        let Some(high) = level.bit().map(|high| high != sck.is_inverted) else {
            if let Some(finding) = Finding::unclear_input(level, sck.net, time, BY) {
                cx.report(finding);
            }
            return;
        };
        if std::mem::replace(&mut self.clocked.high, high) == high {
            return;
        }
        // "The minimum low and high periods must each be longer than two
        // peripheral clock cycles": section 25.3.2.2. Table 36-19 has two as
        // enough.
        let cycle = cx.clock.time_of_edge(cx.cycle + 1) - cx.time();
        if self.clocked.last.replace(time).is_some_and(|last| time - last < cycle * 2) {
            cx.report(Finding::clock_frequency(sck.net, time, BY));
        }
        let is_leading = !self.is_idle(high);
        if self.clocked.edges == 0 {
            if !is_leading {
                cx.fault(PeripheralFault::Unmodelled {
                    what: "a byte of the SPI as slave that starts with SCK away from its idle \
                           level (SPI.CTRLB.MODE)",
                });
                return;
            }
            self.clocked.bits = 0;
            self.change(cx.cycle, Regs::reception_start);
        }
        let index = self.clocked.edges / 2;
        self.clocked.edges += 1;
        let has_phase = self.ctrlb & PHASE != 0;
        if is_leading != has_phase {
            let pin = Regs::pin(&self.wires.mosi_in, cx);
            let high = pin.and_then(|pin| Regs::sample(pin, time, cx));
            self.clocked.bits |= u8::from(high == Some(true)) << self.place(index);
        } else if has_phase {
            self.miso = self.bit(index);
        } else if index < 7 {
            self.miso = self.bit(index + 1);
        }
        if self.clocked.edges == EDGES {
            self.clocked.edges = 0;
            self.byte_end(self.clocked.bits, cx.cycle + SYNCHRONISER_CYCLES);
            if self.ctrlb & PHASE == 0 {
                self.miso = self.bit(0);
            }
        }
    }

    // The registers.

    /// Start in the role that CTRLA has.
    fn role_take(&mut self, cx: &mut BusCx) {
        self.started = None;
        self.due.clear();
        self.clocked = Clocked { seen: cx.time(), ..Clocked::default() };
        self.pins_take(cx);
        if self.role() == Role::Slave {
            self.miso = self.bit(0);
            if let Some(pin) = Regs::pin(&self.wires.sck_in, cx) {
                self.clocked.high = pin.now(cx.nets).unwrap_or(self.ctrlb & POLARITY != 0);
            }
            self.slave_catch_up(cx);
        }
        self.ss_check(cx);
    }

    fn ctrla_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let value = value & (DORD | MASTER | CLK2X | PRESC | ENABLE);
        let changed = self.ctrla ^ value;
        // With ENABLE cleared the byte is lost.
        if self.is_busy() && changed != 0 && value & ENABLE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of the settings during a byte (SPI.CTRLA)",
            });
        }
        self.ctrla = value;
        if changed & (ENABLE | MASTER) != 0 {
            self.role_take(cx);
        } else if changed & DORD != 0 {
            self.miso = self.bit(0);
        }
        Ok(())
    }

    fn ctrlb_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let value = value & (BUFEN | BUFWR | SSD | POLARITY | PHASE);
        let changed = self.ctrlb ^ value;
        if self.is_busy() && changed != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of the settings during a byte (SPI.CTRLB)",
            });
        }
        let has_data = self.flags != 0 || self.waiting.is_some() || !self.received.is_empty();
        if changed & BUFEN != 0 && (has_data || !self.due.is_empty()) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of buffer mode with a flag set or a byte in a buffer \
                       (SPI.CTRLB.BUFEN)",
            });
        }
        self.change(cx.cycle, |regs| regs.ctrlb = value);
        if changed & POLARITY != 0 && self.role() == Role::Master {
            self.wires.sck.drive(Drives::value(value & POLARITY != 0), cx);
        }
        self.ss_check(cx);
        Ok(())
    }

    /// Clear the flags that INTFLAGS had when it was last read, as an access of
    /// DATA does in normal mode.
    fn seen_clear(&mut self) {
        let seen = std::mem::take(&mut self.seen);
        if !self.is_buffered() {
            self.flags &= !seen;
        }
    }

    fn data_read(&mut self) -> u8 {
        self.seen_clear();
        if self.is_buffered() {
            if let Some(byte) = self.received.pop_front() {
                self.last_read = byte;
            }
            let late = self.late.take();
            self.received.extend(late);
            self.flags &= !BUFOVF;
        }
        self.last_read
    }

    fn data_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.seen_clear();
        if self.role() == Role::Off {
            return Err(PeripheralFault::Unmodelled {
                what: "a write of SPI.DATA with the SPI disabled",
            });
        }
        let is_master = self.role() == Role::Master;
        if self.is_buffered() {
            // "The value 0x45 will be lost": section 25.3.2.2.2.
            if self.waiting.is_none() {
                self.waiting = Some(value);
                let is_direct = self.ctrlb & BUFWR != 0 && !self.is_selected && !self.is_loaded;
                if if is_master { self.started.is_none() } else { is_direct } {
                    self.due.push_front((cx.cycle + 1, Due::Load));
                }
            }
            return Ok(());
        }
        if self.is_busy() {
            if is_master {
                // "A premature write will cause corruption of the transmitted
                // data": section 25.3.2.1.1.
                return Err(PeripheralFault::Undefined {
                    what: "a write of SPI.DATA during a byte as master, which corrupts it",
                });
            }
            self.flags |= WRCOL;
            return Ok(());
        }
        self.shift = value;
        if is_master {
            self.started = Some(cx.cycle);
        } else {
            self.miso = self.bit(0);
        }
        Ok(())
    }

    fn intflags_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.is_buffered() && value & RXCIF != 0 && !self.received.is_empty() {
            return Err(PeripheralFault::Unmodelled {
                what: "a write of a one to RXCIF with bytes in the receive buffer (SPI.INTFLAGS)",
            });
        }
        let clears = if self.is_buffered() { TXCIF | SSIF | BUFOVF } else { IF | WRCOL };
        self.flags &= !(value & clears);
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        let value = match addr - self.base {
            CTRLA => self.ctrla,
            CTRLB => self.ctrlb,
            INTCTRL => self.intctrl,
            INTFLAGS => {
                self.seen = self.intflags();
                self.seen
            }
            DATA => self.data_read(),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        let value = value as u8;
        match addr - self.base {
            CTRLA => self.ctrla_write(value, cx)?,
            CTRLB => self.ctrlb_write(value, cx)?,
            INTCTRL => {
                self.change(cx.cycle, |regs| regs.intctrl = value & (BUFFER_ENABLES | IE));
            }
            INTFLAGS => self.intflags_write(value)?,
            DATA => self.data_write(value, cx)?,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.is_requesting() && self.raised < cycle) << self.irq
    }

    /// "The IF is cleared by hardware when executing the corresponding
    /// interrupt vector": section 25.5.4.
    fn acknowledge(&mut self, irq: u32, _: &mut BusCx) -> bool {
        let is_cleared = irq == self.irq && !self.is_buffered() && self.flags & IF != 0;
        if is_cleared {
            self.flags &= !IF;
        }
        is_cleared
    }

    /// The SPI runs in idle mode alone. Table 11-1.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let is_at_work = self.is_busy() || !self.due.is_empty() || self.is_selected;
        if mode.is_some() && self.role() != Role::Off && is_at_work {
            return Err(PeripheralFault::Unmodelled {
                what: "a sleep mode that stops the clock while the SPI is at work or selected",
            });
        }
        if self.asleep && mode.is_none() && self.role() == Role::Slave {
            if self.is_ss_low(cx) {
                return Err(PeripheralFault::Unmodelled {
                    what: "the SPI as a slave that was selected in a sleep mode without its clock",
                });
            }
            self.clocked.seen = cx.time();
            self.clocked.last = None;
            if let Some(pin) = Regs::pin(&self.wires.sck_in, cx) {
                self.clocked.high = pin.now(cx.nets).unwrap_or(self.clocked.high);
            }
        }
        self.asleep = mode.is_some();
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
