//! A programmable I/O block, PIO0 or PIO1: RP2040 datasheet chapter 3.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Pio`], with its four state machines ([`sm`]), and what
//! happens over time is [`run`].
//!
//! # What is modelled
//!
//! The instruction memory, the FIFOs, joined or not, and the four state
//! machines, which execute JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ and SET
//! with their delays, wrap, and instructions written to SMx_INSTR or
//! executed by OUT EXEC and MOV EXEC. The IRQ flags between the state
//! machines, with IRQ and IRQ_FORCE. The OUT, SET and IN pin mappings, the
//! output priority between the state machines, and the input synchronisers
//! and their bypass. The block's output level and output enable for each
//! GPIO are nets inside the chip, [`Outputs`], which a pin whose function
//! select is the block's (function 6 for PIO0 and 7 for PIO1, table 280)
//! follows. A block held in reset drives them low.
//!
//! A fault when selected: side-set, autopull and autopush, OUT_STICKY,
//! INLINE_OUT_EN and clock dividers other than 1. The interrupt registers,
//! INTR to IRQ1_INTS, have no model. So do the reserved encodings of the
//! instructions, and the forced instructions whose outcome the datasheet
//! leaves open: one written during a delay, while the instruction latch is
//! taken, or to a disabled state machine where it stalls. A state machine
//! that meets one of those stops its block, and the next access to the
//! block's registers faults.
//!
//! # Timing model
//!
//! A state machine executes an instruction in each cycle of the system
//! clock. An access to a register at the clock edge `c` comes after the
//! cycles before `c` and before cycle `c`: a word written to a TX FIFO at
//! `c` can be pulled in cycle `c`, and an instruction written to SMx_INSTR
//! executes in cycle `c`.
//!
//! "There is a register stage between each state machine and the pin
//! mapping logic, and a register stage between the input mapping logic and
//! each state machine" (section 3.5.6.1). An instruction executed in cycle
//! `t` changes its pins at the edge `t + 1`. A state machine sees in cycle
//! `k` the levels sampled at edge `k` with the synchroniser bypassed, or
//! at edge `k - 2` through it. A sample is the level just before the edge.
//! So "a state machine observing its own outputs" sees them two or four
//! cycles later, as the datasheet says.
//!
//! The state machines catch up when a register is accessed, and [`run`]
//! works out ahead when the pins next change and waits until then, for a
//! write or for a change of a pin the state machines read. A state machine
//! that waits in the same state, such as a stalled PULL, is skipped over
//! rather than executed for every cycle.
// TODO: check on hardware at which cycle a word written to a TX FIFO, a
// read of an RX FIFO, a write of IRQ and an instruction written to
// SMx_INSTR reach the state machines. The model has them at the cycle of
// the access.

mod sm;
#[cfg(test)]
mod tests;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Sim, Time};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::pad::{Pad, PioNets};
use sm::{DEPTH, Env, FJOIN_RX, FJOIN_TX, GPIOS, INSTRUCTIONS, Pins, StateMachine};

const CTRL: u32 = 0x000;
const FSTAT: u32 = 0x004;
const FDEBUG: u32 = 0x008;
const FLEVEL: u32 = 0x00C;
const TXF0: u32 = 0x010;
const RXF0: u32 = 0x020;
const IRQ: u32 = 0x030;
const IRQ_FORCE: u32 = 0x034;
const INPUT_SYNC_BYPASS: u32 = 0x038;
const DBG_PADOUT: u32 = 0x03C;
const DBG_PADOE: u32 = 0x040;
const DBG_CFGINFO: u32 = 0x044;
const INSTR_MEM0: u32 = 0x048;
/// SM0_CLKDIV. The registers of a state machine are SMx_CLKDIV,
/// SMx_EXECCTRL, SMx_SHIFTCTRL, SMx_ADDR, SMx_INSTR and SMx_PINCTRL, and
/// those of the next follow (table 376).
const SM0_CLKDIV: u32 = 0x0C8;
const SM_REGISTERS: u32 = 0x18;
const CLKDIV: u32 = 0x00;
const EXECCTRL: u32 = 0x04;
const SHIFTCTRL: u32 = 0x08;
const ADDR: u32 = 0x0C;
const INSTR: u32 = 0x10;
const PINCTRL: u32 = 0x14;

/// FSTAT after reset, with every FIFO empty (table 378).
const FSTAT_RESET: u32 = 0x0F00_0F00;

/// What DBG_CFGINFO reads as: IMEM_SIZE, SM_COUNT and FIFO_DEPTH (table
/// 383), whose reset is "undef". They are the RP2040's, from sections
/// 3.2.2, 3.1 and 3.2.3.5: 32 instructions, four state machines and FIFOs
/// four words deep.
const CFGINFO: u32 = (INSTRUCTIONS as u32) << 16 | 4 << 8 | DEPTH as u32;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: 0x000, reset: Some(0) },
    Modelled { name: "FSTAT", offset: 0x004, reset: Some(FSTAT_RESET) },
    Modelled { name: "FDEBUG", offset: 0x008, reset: Some(0) },
    Modelled { name: "FLEVEL", offset: 0x00c, reset: Some(0) },
    Modelled { name: "TXF0", offset: 0x010, reset: None },
    Modelled { name: "TXF1", offset: 0x014, reset: None },
    Modelled { name: "TXF2", offset: 0x018, reset: None },
    Modelled { name: "TXF3", offset: 0x01c, reset: None },
    Modelled { name: "RXF0", offset: 0x020, reset: None },
    Modelled { name: "RXF1", offset: 0x024, reset: None },
    Modelled { name: "RXF2", offset: 0x028, reset: None },
    Modelled { name: "RXF3", offset: 0x02c, reset: None },
    Modelled { name: "IRQ", offset: 0x030, reset: Some(0) },
    Modelled { name: "IRQ_FORCE", offset: 0x034, reset: None },
    Modelled { name: "INPUT_SYNC_BYPASS", offset: 0x038, reset: Some(0) },
    Modelled { name: "DBG_PADOUT", offset: 0x03c, reset: Some(0) },
    Modelled { name: "DBG_PADOE", offset: 0x040, reset: Some(0) },
    Modelled { name: "DBG_CFGINFO", offset: 0x044, reset: Some(CFGINFO) },
    Modelled { name: "INSTR_MEM0", offset: 0x048, reset: None },
    Modelled { name: "INSTR_MEM1", offset: 0x04c, reset: None },
    Modelled { name: "INSTR_MEM2", offset: 0x050, reset: None },
    Modelled { name: "INSTR_MEM3", offset: 0x054, reset: None },
    Modelled { name: "INSTR_MEM4", offset: 0x058, reset: None },
    Modelled { name: "INSTR_MEM5", offset: 0x05c, reset: None },
    Modelled { name: "INSTR_MEM6", offset: 0x060, reset: None },
    Modelled { name: "INSTR_MEM7", offset: 0x064, reset: None },
    Modelled { name: "INSTR_MEM8", offset: 0x068, reset: None },
    Modelled { name: "INSTR_MEM9", offset: 0x06c, reset: None },
    Modelled { name: "INSTR_MEM10", offset: 0x070, reset: None },
    Modelled { name: "INSTR_MEM11", offset: 0x074, reset: None },
    Modelled { name: "INSTR_MEM12", offset: 0x078, reset: None },
    Modelled { name: "INSTR_MEM13", offset: 0x07c, reset: None },
    Modelled { name: "INSTR_MEM14", offset: 0x080, reset: None },
    Modelled { name: "INSTR_MEM15", offset: 0x084, reset: None },
    Modelled { name: "INSTR_MEM16", offset: 0x088, reset: None },
    Modelled { name: "INSTR_MEM17", offset: 0x08c, reset: None },
    Modelled { name: "INSTR_MEM18", offset: 0x090, reset: None },
    Modelled { name: "INSTR_MEM19", offset: 0x094, reset: None },
    Modelled { name: "INSTR_MEM20", offset: 0x098, reset: None },
    Modelled { name: "INSTR_MEM21", offset: 0x09c, reset: None },
    Modelled { name: "INSTR_MEM22", offset: 0x0a0, reset: None },
    Modelled { name: "INSTR_MEM23", offset: 0x0a4, reset: None },
    Modelled { name: "INSTR_MEM24", offset: 0x0a8, reset: None },
    Modelled { name: "INSTR_MEM25", offset: 0x0ac, reset: None },
    Modelled { name: "INSTR_MEM26", offset: 0x0b0, reset: None },
    Modelled { name: "INSTR_MEM27", offset: 0x0b4, reset: None },
    Modelled { name: "INSTR_MEM28", offset: 0x0b8, reset: None },
    Modelled { name: "INSTR_MEM29", offset: 0x0bc, reset: None },
    Modelled { name: "INSTR_MEM30", offset: 0x0c0, reset: None },
    Modelled { name: "INSTR_MEM31", offset: 0x0c4, reset: None },
    Modelled { name: "SM0_CLKDIV", offset: 0x0c8, reset: Some(sm::CLKDIV_RESET) },
    Modelled { name: "SM0_EXECCTRL", offset: 0x0cc, reset: Some(sm::EXECCTRL_RESET) },
    Modelled { name: "SM0_SHIFTCTRL", offset: 0x0d0, reset: Some(sm::SHIFTCTRL_RESET) },
    Modelled { name: "SM0_ADDR", offset: 0x0d4, reset: Some(0) },
    Modelled { name: "SM0_INSTR", offset: 0x0d8, reset: None },
    Modelled { name: "SM0_PINCTRL", offset: 0x0dc, reset: Some(sm::PINCTRL_RESET) },
    Modelled { name: "SM1_CLKDIV", offset: 0x0e0, reset: Some(sm::CLKDIV_RESET) },
    Modelled { name: "SM1_EXECCTRL", offset: 0x0e4, reset: Some(sm::EXECCTRL_RESET) },
    Modelled { name: "SM1_SHIFTCTRL", offset: 0x0e8, reset: Some(sm::SHIFTCTRL_RESET) },
    Modelled { name: "SM1_ADDR", offset: 0x0ec, reset: Some(0) },
    Modelled { name: "SM1_INSTR", offset: 0x0f0, reset: None },
    Modelled { name: "SM1_PINCTRL", offset: 0x0f4, reset: Some(sm::PINCTRL_RESET) },
    Modelled { name: "SM2_CLKDIV", offset: 0x0f8, reset: Some(sm::CLKDIV_RESET) },
    Modelled { name: "SM2_EXECCTRL", offset: 0x0fc, reset: Some(sm::EXECCTRL_RESET) },
    Modelled { name: "SM2_SHIFTCTRL", offset: 0x100, reset: Some(sm::SHIFTCTRL_RESET) },
    Modelled { name: "SM2_ADDR", offset: 0x104, reset: Some(0) },
    Modelled { name: "SM2_INSTR", offset: 0x108, reset: None },
    Modelled { name: "SM2_PINCTRL", offset: 0x10c, reset: Some(sm::PINCTRL_RESET) },
    Modelled { name: "SM3_CLKDIV", offset: 0x110, reset: Some(sm::CLKDIV_RESET) },
    Modelled { name: "SM3_EXECCTRL", offset: 0x114, reset: Some(sm::EXECCTRL_RESET) },
    Modelled { name: "SM3_SHIFTCTRL", offset: 0x118, reset: Some(sm::SHIFTCTRL_RESET) },
    Modelled { name: "SM3_ADDR", offset: 0x11c, reset: Some(0) },
    Modelled { name: "SM3_INSTR", offset: 0x120, reset: None },
    Modelled { name: "SM3_PINCTRL", offset: 0x124, reset: Some(sm::PINCTRL_RESET) },
];

// Fields of SMx_EXECCTRL, SMx_SHIFTCTRL and SMx_PINCTRL that have no
// model (tables 397, 398 and 401), and the bits that are not reserved.
const EXEC_STALLED: u32 = 1 << 31;
const SIDE_EN: u32 = 1 << 30;
const INLINE_OUT_EN: u32 = 1 << 18;
const OUT_STICKY: u32 = 1 << 17;
const EXECCTRL_BITS: u32 = 0x7FFF_FF9F;
const AUTOPULL: u32 = 1 << 17;
const AUTOPUSH: u32 = 1 << 16;
const SHIFTCTRL_BITS: u32 = 0xFFFF_0000;
const CLKDIV_BITS: u32 = 0xFFFF_FF00;

/// How many cycles of a state machine depend on levels sampled before
/// they began: the synchroniser's two and the register stage's one.
const SETTLE: u64 = 3;

/// How far [`run`] looks ahead for a change of the pins, in cycles, before
/// it looks again.
const LOOKAHEAD: u64 = 4096;

/// A PIO block's output levels and output enables for the GPIOs: nets
/// inside the chip, and the block's drivers on them.
#[derive(Clone, Copy)]
pub(crate) struct Outputs {
    out: [(NetId, DriverId); GPIOS as usize],
    oe: [(NetId, DriverId); GPIOS as usize],
}

impl Outputs {
    /// The outputs of PIO`block`, low as after reset.
    pub(crate) fn new(sim: &mut Sim, block: usize) -> Outputs {
        let mut net = |name: String| {
            let net = sim.add_net(&name);
            let driver = sim.add_driver(net);
            sim.drive(driver, Drive::Low);
            (net, driver)
        };
        Outputs {
            out: std::array::from_fn(|pin| net(format!("PIO{block}_OUT{pin}"))),
            oe: std::array::from_fn(|pin| net(format!("PIO{block}_OE{pin}"))),
        }
    }

    /// The nets for GPIO `pin`.
    pub(crate) fn nets(&self, pin: usize) -> PioNets {
        PioNets { out: self.out[pin].0, oe: self.oe[pin].0 }
    }

    /// Drive the levels `out` and the enables `oe`, a bit for each GPIO.
    pub(crate) fn drive(&self, out: u32, oe: u32, cx: &mut BusCx) {
        for (bits, nets) in [(out, &self.out), (oe, &self.oe)] {
            for (pin, &(_, driver)) in nets.iter().enumerate() {
                let drive = if bits >> pin & 1 != 0 { Drive::High } else { Drive::Low };
                if cx.nets.drive_of(driver) != drive {
                    cx.drive(driver, drive);
                }
            }
        }
    }
}

#[derive(Clone)]
pub(crate) struct Pio {
    /// 0 for PIO0 and 1 for PIO1.
    index: usize,
    outputs: Outputs,
    instructions: [u16; INSTRUCTIONS],
    sms: [StateMachine; 4],
    /// SM_ENABLE of CTRL.
    enabled: u8,
    /// The IRQ flags.
    irq: u8,
    bypass: u32,
    /// The output levels and output enables the block drives the GPIOs
    /// with, as DBG_PADOUT and DBG_PADOE read.
    out: u32,
    oe: u32,
    fdebug: u32,
    /// The next cycle the state machines execute.
    cycle: u64,
    /// How often RESETS had put the block into reset when the registers
    /// were last looked at.
    resets: u32,
    /// What a state machine met that has no model.
    failed: Option<&'static str>,
}

impl Pio {
    pub(crate) fn new(index: usize, outputs: Outputs) -> Pio {
        Pio {
            index,
            outputs,
            instructions: [0; INSTRUCTIONS],
            sms: [0, 1, 2, 3].map(StateMachine::new),
            enabled: 0,
            irq: 0,
            bypass: 0,
            out: 0,
            oe: 0,
            fdebug: 0,
            cycle: 0,
            resets: 0,
            failed: None,
        }
    }

    /// The name the block's findings give.
    fn name(&self) -> &'static str {
        ["PIO0", "PIO1"][self.index]
    }

    /// Reset the registers if RESETS has put the block into reset since
    /// they were last looked at.
    fn sync(&mut self, cx: &BusCx) {
        let resets = cx.shared::<Shared>().pio_resets[self.index];
        if resets != self.resets {
            self.reset();
            self.resets = resets;
        }
    }

    /// Execute the cycles before `cx.cycle`, and have the pins driven as
    /// the block says. Fails if a state machine met something without a
    /// model, then or before.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), Refused> {
        self.sync(cx);
        let until = cx.cycle;
        let mut pins = Sampled { by: self.name(), cx: &mut *cx, failed: None };
        self.advance(until, &mut pins);
        if let Some(what) = pins.failed {
            self.failed.get_or_insert(what);
        }
        self.publish(cx);
        self.failed.map_or(Ok(()), |what| Err(Refused::Unmodelled(what)))
    }

    /// Execute the cycles up to `until`, reading the pins from `pins`.
    ///
    /// A cycle that changes nothing, after the levels sampled before the
    /// first have passed the synchronisers, would change nothing again
    /// until a register access or a change of a pin it reads. Either comes
    /// at `until` or later, so the cycles up to it are skipped.
    fn advance(&mut self, until: u64, pins: &mut dyn Pins) {
        let start = self.cycle;
        while self.cycle < until && self.failed.is_none() {
            let changed = self.step(pins);
            if !changed && self.cycle > start + SETTLE {
                self.cycle = until;
            }
        }
    }

    /// Execute one cycle, and say whether it changed anything.
    ///
    /// "For each GPIO, PIO collates the writes from all four state
    /// machines, and applies the write from the highest-numbered state
    /// machine", and "If no state machine asserts a write to a GPIO's level
    /// or direction, the value does not change" (section 3.5.6.1). "When a
    /// flag is both set and cleared on the same cycle, the set takes
    /// precedence and the clear is ignored" (section 3.2.7).
    fn step(&mut self, pins: &mut dyn Pins) -> bool {
        let before = (self.sms, self.irq, self.out, self.oe, self.fdebug);
        let mut env = Env {
            instructions: &self.instructions,
            irq: self.irq,
            bypass: self.bypass,
            cycle: self.cycle,
            pins,
        };
        let (mut set, mut clear) = (0, 0);
        for (index, sm) in self.sms.iter_mut().enumerate() {
            match sm.step(self.enabled >> index & 1 != 0, &mut env) {
                Ok(fx) => {
                    if let Some((mask, levels)) = fx.out {
                        self.out = self.out & !mask | levels;
                    }
                    if let Some((mask, enables)) = fx.oe {
                        self.oe = self.oe & !mask | enables;
                    }
                    (set, clear) = (set | fx.irq_set, clear | fx.irq_clear);
                    self.fdebug |= fx.fdebug;
                }
                Err(what) => {
                    self.failed = Some(what);
                    break;
                }
            }
        }
        self.irq = self.irq & !clear | set;
        self.cycle += 1;
        before != (self.sms, self.irq, self.out, self.oe, self.fdebug)
    }

    /// The edge at which the block next changes its pins, if nothing else
    /// happens first, and the pins it reads until then.
    fn next_change(&self, nets: &Nets, clock: &Clock, pads: &[Pad; 30]) -> (Option<u64>, u32) {
        if self.failed.is_some() {
            return (None, 0);
        }
        let mut pins = Lookahead { nets, clock, pads, read: 0 };
        let mut ahead = self.clone();
        let start = ahead.cycle;
        while ahead.cycle < start + LOOKAHEAD {
            let outputs = (ahead.out, ahead.oe);
            let changed = ahead.step(&mut pins);
            // A failure, at the edge after it, for the block to meet it.
            if ahead.failed.is_some() || (ahead.out, ahead.oe) != outputs {
                return (Some(ahead.cycle), pins.read);
            }
            if !changed && ahead.cycle > start + SETTLE {
                return (None, pins.read);
            }
        }
        (Some(ahead.cycle), pins.read)
    }

    /// Drive the block's outputs.
    fn publish(&self, cx: &mut BusCx) {
        self.outputs.drive(self.out, self.oe, cx);
    }

    /// FSTAT: a FIFO of no depth, the other of a joined pair, is "both
    /// full and empty" (table 398).
    fn fstat(&self) -> u32 {
        self.sms.iter().enumerate().fold(0, |fstat, (index, sm)| {
            let (tx, rx) = sm.depths();
            let flags = u32::from(sm.tx.len() == 0) << 24
                | u32::from(sm.tx.len() == tx) << 16
                | u32::from(sm.rx.len() == 0) << 8
                | u32::from(sm.rx.len() == rx);
            fstat | flags << index
        })
    }

    fn flevel(&self) -> u32 {
        self.sms.iter().enumerate().fold(0, |flevel, (index, sm)| {
            flevel | ((sm.rx.len() as u32) << 4 | sm.tx.len() as u32) << (8 * index)
        })
    }
}

/// The pins as a state machine sees them while it catches up: from the
/// nets' histories, with the findings of a read.
struct Sampled<'a, 'b> {
    by: &'static str,
    cx: &'a mut BusCx<'b>,
    /// A read of a pad that refused it.
    failed: Option<&'static str>,
}

impl Pins for Sampled<'_, '_> {
    fn sample(&mut self, pin: u32, edge: u64) -> bool {
        let time = just_before(self.cx.clock, edge);
        let pad = self.cx.shared::<Shared>().bank0[pin as usize];
        pad.input_at(self.by, time, self.cx).unwrap_or_else(|refused| {
            if let Refused::Unmodelled(what) = refused {
                self.failed.get_or_insert(what);
            }
            false
        })
    }
}

/// The pins as [`Pio::next_change`] sees them ahead: as they are now, for
/// times to come. It notes which it reads.
struct Lookahead<'a> {
    nets: &'a Nets,
    clock: &'a Clock,
    pads: &'a [Pad; 30],
    read: u32,
}

impl Pins for Lookahead<'_> {
    fn sample(&mut self, pin: u32, edge: u64) -> bool {
        self.read |= 1 << pin;
        let pad = &self.pads[pin as usize];
        let time = just_before(self.clock, edge);
        pad.input_enabled() && self.nets.level_at(pad.net, time) == Level::High
    }
}

/// The time just before the clock edge `edge`, when a flip-flop samples.
fn just_before(clock: &Clock, edge: u64) -> Time {
    Time::from_ps(clock.time_of_edge(edge).as_ps().saturating_sub(1))
}

/// Run the state machines, for as long as the chip runs: drive the pins
/// when they change, and look ahead again whenever a register is written
/// or a pin the state machines read changes.
pub(crate) async fn run(cx: Cx<Bus<Pio>>) {
    loop {
        let (next, inputs) = cx.access(|pio, bus| {
            if pio.in_reset(bus) {
                return (None, Vec::new());
            }
            // A failure waits for the next access to the registers.
            let _ = pio.block.catch_up(bus);
            let pads = bus.shared::<Shared>().bank0;
            let (next, read) = pio.block.next_change(bus.nets, bus.clock, &pads);
            let inputs = (0..GPIOS).filter(|pin| read >> pin & 1 != 0);
            (next, inputs.map(|pin| pads[pin as usize].net).collect::<Vec<NetId>>())
        });
        let mut waits: Vec<_> = inputs.into_iter().map(|net| cx.changed(net)).collect();
        waits.push(cx.written());
        waits.extend(next.map(|cycle| cx.until(cycle)));
        first(waits).await;
    }
}

/// The state machine whose register is at `offset` among those of the
/// state machines, and the offset among its own.
fn sm_register(offset: u32) -> Option<(usize, u32)> {
    let offset = offset.checked_sub(SM0_CLKDIV)?;
    let index = (offset / SM_REGISTERS) as usize;
    (index < 4).then_some((index, offset % SM_REGISTERS))
}

impl Block for Pio {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.catch_up(cx)?;
        match offset {
            CTRL => Ok(u32::from(self.enabled)),
            FSTAT => Ok(self.fstat()),
            FDEBUG => Ok(self.fdebug),
            FLEVEL => Ok(self.flevel()),
            TXF0..RXF0 => Err(Refused::Unmodelled("a read of the write-only TXFn")),
            RXF0..IRQ => {
                // "The data returned to the system on a read from an empty
                // FIFO is undefined" (table 382).
                let sm = &mut self.sms[((offset - RXF0) / 4) as usize];
                let word = sm.rx.pop().ok_or(Refused::Unmodelled(
                    "a read of RXFn with the RX FIFO empty, whose data is undefined",
                ))?;
                // A state machine may wait for the room.
                cx.wake();
                Ok(word)
            }
            IRQ => Ok(u32::from(self.irq)),
            IRQ_FORCE => Err(Refused::Unmodelled("a read of the write-only IRQ_FORCE")),
            INPUT_SYNC_BYPASS => Ok(self.bypass),
            DBG_PADOUT => Ok(self.out),
            DBG_PADOE => Ok(self.oe),
            DBG_CFGINFO => Ok(CFGINFO),
            INSTR_MEM0..SM0_CLKDIV => {
                Err(Refused::Unmodelled("a read of the write-only instruction memory"))
            }
            _ => {
                let (index, register) = sm_register(offset).ok_or(Refused::NoModel)?;
                let sm = &self.sms[index];
                match register {
                    CLKDIV => Ok(sm.clkdiv),
                    EXECCTRL => Ok(sm.execctrl | if sm.exec_stalled { EXEC_STALLED } else { 0 }),
                    SHIFTCTRL => Ok(sm.shiftctrl),
                    ADDR => Ok(u32::from(sm.pc)),
                    // "Read to see the instruction currently addressed by
                    // state machine 0's program counter" (table 376).
                    INSTR => Ok(u32::from(self.instructions[usize::from(sm.pc)])),
                    PINCTRL => Ok(sm.pinctrl),
                    _ => Err(Refused::NoModel),
                }
            }
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.catch_up(cx)?;
        match offset {
            CTRL => {
                // CLKDIV_RESTART restarts the dividers' phase, which a
                // divider of 1 does not have.
                self.enabled = (value & 0xF) as u8;
                for (index, sm) in self.sms.iter_mut().enumerate() {
                    if value >> (4 + index) & 1 != 0 {
                        sm.restart();
                    }
                }
            }
            FDEBUG => self.fdebug &= !(value & 0x0F0F_0F0F),
            TXF0..RXF0 => {
                // "Attempting to write to a full FIFO has no effect on the
                // FIFO state or contents, and sets the sticky
                // FDEBUG_TXOVER error flag for this FIFO" (table 381).
                let index = ((offset - TXF0) / 4) as usize;
                let sm = &mut self.sms[index];
                if sm.tx.len() == sm.depths().0 {
                    self.fdebug |= 1 << (16 + index);
                } else {
                    sm.tx.push(value);
                }
            }
            IRQ => self.irq &= !(value as u8),
            IRQ_FORCE => self.irq |= value as u8,
            INPUT_SYNC_BYPASS => self.bypass = value,
            INSTR_MEM0..SM0_CLKDIV => {
                self.instructions[((offset - INSTR_MEM0) / 4) as usize] = value as u16;
            }
            FSTAT | FLEVEL | RXF0..IRQ | DBG_PADOUT | DBG_PADOE | DBG_CFGINFO => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ => {
                let (index, register) = sm_register(offset).ok_or(Refused::NoModel)?;
                let sm = &mut self.sms[index];
                match register {
                    CLKDIV => {
                        if value & CLKDIV_BITS != sm::CLKDIV_RESET {
                            return Err(Refused::Unmodelled("a clock divider other than 1"));
                        }
                        sm.clkdiv = value & CLKDIV_BITS;
                    }
                    EXECCTRL => {
                        if value & SIDE_EN != 0 {
                            return Err(Refused::Unmodelled("side-set"));
                        }
                        if value & (OUT_STICKY | INLINE_OUT_EN) != 0 {
                            return Err(Refused::Unmodelled("OUT_STICKY and INLINE_OUT_EN"));
                        }
                        sm.execctrl = value & EXECCTRL_BITS;
                    }
                    SHIFTCTRL => {
                        if value & (AUTOPULL | AUTOPUSH) != 0 {
                            return Err(Refused::Unmodelled("autopull and autopush"));
                        }
                        // "FIFOs are flushed when this bit is changed"
                        // (table 398).
                        if (sm.shiftctrl ^ value) & (FJOIN_RX | FJOIN_TX) != 0 {
                            (sm.tx, sm.rx) = Default::default();
                        }
                        sm.shiftctrl = value & SHIFTCTRL_BITS;
                    }
                    ADDR => return Err(Refused::Unmodelled("a write to a read-only register")),
                    INSTR => sm.forced = Some(value as u16),
                    PINCTRL => {
                        // SIDESET_COUNT, SET_COUNT "in the range 0 to 5
                        // inclusive", and OUT_COUNT "0 to 32" (table 401).
                        if value >> 29 != 0 {
                            return Err(Refused::Unmodelled("side-set"));
                        }
                        if value >> 26 & 7 > 5 || value >> 20 & 0x3F > 32 {
                            return Err(Refused::Unmodelled("a pin count out of its range"));
                        }
                        sm.pinctrl = value;
                    }
                    _ => return Err(Refused::NoModel),
                }
            }
        }
        Ok(())
    }

    fn reset(&mut self) {
        *self =
            Pio { resets: self.resets, cycle: self.cycle, ..Pio::new(self.index, self.outputs) };
    }

    fn chip_reset(&mut self, _: microsim_core::peripheral::Reset, cx: &mut BusCx) {
        self.reset();
        self.publish(cx);
    }
}
