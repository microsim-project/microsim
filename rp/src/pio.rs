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
//! with their delays and side-sets, wrap, autopush and autopull, and
//! instructions written to SMx_INSTR or executed by OUT EXEC and MOV EXEC.
//! The state machines' clock dividers ([`clkdiv`]), with CLKDIV_RESTART.
//! The IRQ flags between the state machines, with IRQ and IRQ_FORCE, and
//! the block's two interrupts, IRQ_0 and IRQ_1, from the FIFO levels and
//! IRQ flags 0 to 3 through INTR and the INTE, INTF and INTS of each. The
//! FIFOs' DREQs, which pace the DMA ([`crate::dreq`]). The OUT, SET,
//! side-set and IN pin mappings, OUT_STICKY and INLINE_OUT_EN, the
//! output priority between the state machines, and the input synchronisers
//! and their bypass. The block's output level and output enable for each
//! GPIO are nets inside the chip, [`Outputs`], which a pin whose function
//! select is the block's (function 6 for PIO0 and 7 for PIO1, table 280)
//! follows. A block held in reset drives them low.
//!
//! Not modelled, and faults: the reserved encodings of the instructions,
//! what the datasheet leaves undefined or open, such as a MOV from the OSR
//! with autopull or a clock divider with INT 0 and FRAC not 0, and the
//! forced instructions whose outcome it leaves open: one written during a
//! delay, while the instruction latch has one of OUT EXEC or MOV EXEC, or to a
//! disabled state machine where it stalls. A state machine that meets one of
//! those stops its block, and the next access to the block's registers faults.
//! A core's access to a FIFO whose DREQ paces a busy DMA channel faults too.
//!
//! # Timing model
//!
//! A state machine executes an instruction in each cycle of the system
//! clock in which its clock divider pulses, which with a divisor of 1 is
//! every cycle. An access to a register at the clock edge `c` comes after
//! the cycles before `c` and before cycle `c`: a word written to a TX FIFO
//! at `c` can be pulled in cycle `c`, and an instruction written to
//! SMx_INSTR executes in cycle `c`, whether the divider pulses or not. What
//! a write of CTRL does comes a cycle later: a state machine that it enables
//! first executes in cycle `c + 1`. A divider that it restarts pulses in cycle
//! `c + 1` and not in cycle `c`. A new divisor counts from a pulse in cycle
//! `c + 1` or later, and the room that a read of an RX FIFO makes can be pushed
//! into from that cycle too. The datasheet gives none of these, which are as
//! measured on an RP2040 B1.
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
//! The interrupts follow what the block's registers are at an edge, and
//! are requested from the second edge after it, as measured on an RP2040 B1.
//!
//! The state machines catch up when a register is accessed, and [`run`]
//! works out ahead when the pins or the interrupts next change and waits
//! until then, for a write or for a change of a pin the state machines
//! read. A state machine that waits in the same state, such as a stalled
//! PULL, is skipped over rather than executed for every cycle, and so are
//! the cycles in which no divider pulses.

mod clkdiv;
mod sm;
#[cfg(all(test, feature = "rp2040"))]
mod tests;

use clkdiv::Divider;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{self, Clock, Time, first};
use sm::{DEPTH, Env, FJOIN_RX, FJOIN_TX, GPIOS, INSTRUCTIONS, Pins, StateMachine};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused, Requests};
use crate::dreq::Dreq;
use crate::pad::{Pad, PioNets};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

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
const INTR: u32 = 0x128;
const IRQ0_INTE: u32 = 0x12C;
const IRQ0_INTF: u32 = 0x130;
const IRQ0_INTS: u32 = 0x134;
const IRQ1_INTE: u32 = 0x138;
const IRQ1_INTF: u32 = 0x13C;
const IRQ1_INTS: u32 = 0x140;
/// The bits of INTR, IRQx_INTE, IRQx_INTF and IRQx_INTS (tables 408 to
/// 414).
const INT_BITS: u32 = 0xFFF;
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

/// INTR after reset, with every TX FIFO not full, as an RP2040 B1 has it.
/// Table 408 gives 0, but INTR is status, and FSTAT's reset in table 378 has
/// the TX FIFOs empty.
const INTR_RESET: u32 = 0x0F0;

/// What DBG_CFGINFO reads as: IMEM_SIZE, SM_COUNT and FIFO_DEPTH (table
/// 388), whose reset is "undef". They are the RP2040's, from sections
/// 3.2.2, 3.1 and 3.2.3.5: 32 instructions, four state machines and FIFOs
/// four words deep.
/// The words the DREQs carry after reset, with every FIFO empty: those
/// the TX FIFOs have room for, then those the RX FIFOs hold.
pub(crate) const RESET_WORDS: [usize; 8] = [DEPTH, DEPTH, DEPTH, DEPTH, 0, 0, 0, 0];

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
    Modelled { name: "INTR", offset: 0x128, reset: Some(INTR_RESET) },
    Modelled { name: "IRQ0_INTE", offset: 0x12c, reset: Some(0) },
    Modelled { name: "IRQ0_INTF", offset: 0x130, reset: Some(0) },
    Modelled { name: "IRQ0_INTS", offset: 0x134, reset: Some(0) },
    Modelled { name: "IRQ1_INTE", offset: 0x138, reset: Some(0) },
    Modelled { name: "IRQ1_INTF", offset: 0x13c, reset: Some(0) },
    Modelled { name: "IRQ1_INTS", offset: 0x140, reset: Some(0) },
];

// The bits of SMx_EXECCTRL and SMx_SHIFTCTRL that are not reserved, and
// EXEC_STALLED (tables 391 and 392).
const EXEC_STALLED: u32 = 1 << 31;
const EXECCTRL_BITS: u32 = 0x7FFF_FF9F;
const SHIFTCTRL_BITS: u32 = 0xFFFF_0000;
const CLKDIV_BITS: u32 = 0xFFFF_FF00;

/// How many cycles of a state machine depend on levels sampled before
/// they began: the synchroniser's two and the register stage's one.
const SETTLE: u64 = 3;

/// How far [`run`] looks ahead for a change of the pins, in cycles in
/// which a state machine executes, before it looks again.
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
    pub(crate) fn new(sim: &mut sim::Builder, block: usize) -> Outputs {
        let mut net = |name: String| {
            let net = sim.net_add(&name);
            let driver = sim.driver_add(net, INTERNAL);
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

/// A write that the state machines see from the cycle `from` on, of `value` to
/// the register at `offset`.
#[derive(Clone, Copy)]
struct Late {
    from: u64,
    offset: u32,
    value: u32,
}

#[derive(Clone)]
pub(crate) struct Pio {
    /// 0 for PIO0 and 1 for PIO1.
    index: usize,
    outputs: Outputs,
    /// The DREQs of the TX FIFOs and then of the RX FIFOs.
    dreqs: [Dreq; 8],
    /// The words the DREQs were last driven with. The nets show a drive
    /// only once the access is over, so they cannot say.
    offered: [usize; 8],
    instructions: [u16; INSTRUCTIONS],
    sms: [StateMachine; 4],
    /// SM_ENABLE of CTRL.
    enabled: u8,
    /// A write of CTRL or SMx_CLKDIV that the state machines do not see yet.
    late: Option<Late>,
    /// The IRQ flags.
    irq: u8,
    bypass: u32,
    /// The output levels and output enables the block drives the GPIOs
    /// with, as DBG_PADOUT and DBG_PADOE read.
    out: u32,
    oe: u32,
    fdebug: u32,
    /// The clock dividers of the state machines.
    dividers: [Divider; 4],
    /// The numbers of the block's interrupts, IRQ_0 and IRQ_1, among the
    /// chip's.
    interrupts: [u32; 2],
    /// IRQ0_INTE and IRQ1_INTE.
    inte: [u32; 2],
    /// IRQ0_INTF and IRQ1_INTF.
    intf: [u32; 2],
    requests: Requests,
    /// The next cycle the state machines execute.
    cycle: u64,
    /// What a state machine met that has no model.
    failed: Option<&'static str>,
}

impl Pio {
    /// PIO`index` as after reset, with `outputs`, the DREQs `dreqs` of its
    /// TX FIFOs and then its RX FIFOs, and the interrupts `interrupts`,
    /// IRQ_0 and IRQ_1.
    pub(crate) fn new(
        index: usize,
        outputs: Outputs,
        dreqs: [Dreq; 8],
        interrupts: [u32; 2],
    ) -> Pio {
        Pio {
            index,
            outputs,
            dreqs,
            offered: RESET_WORDS,
            instructions: [0; INSTRUCTIONS],
            sms: [0, 1, 2, 3].map(StateMachine::new),
            enabled: 0,
            late: None,
            irq: 0,
            bypass: 0,
            out: 0,
            oe: 0,
            fdebug: 0,
            dividers: [Divider::restarted(0); 4],
            interrupts,
            inte: [0; 2],
            intf: [0; 2],
            requests: Requests::default(),
            cycle: 0,
            failed: None,
        }
    }

    /// The name the block's findings give.
    fn name(&self) -> &'static str {
        ["PIO0", "PIO1"][self.index]
    }

    /// Execute the cycles before `cx.cycle`, and have the pins driven as
    /// the block says. Fails if a state machine met something without a
    /// model, then or before.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), Refused> {
        let until = cx.cycle;
        let mut pins = Sampled { by: self.name(), cx: &mut *cx };
        self.advance(until, &mut pins);
        self.publish(cx);
        self.request(cx.cycle);
        self.failed.map_or(Ok(()), |what| Err(Refused::Unmodelled(what)))
    }

    /// Execute the cycles up to `until`, reading the pins from `pins`.
    ///
    /// Only the cycles in which a state machine's clock divider pulses
    /// are executed: in the others nothing happens. A state machine whose
    /// cycle changes nothing, once the levels sampled before the first
    /// have passed the synchronisers, would change nothing again until
    /// something else changes: a register access, a change of a pin it
    /// reads, or what another state machine does. Once that holds for
    /// every state machine that executes, the cycles up to `until` are
    /// skipped.
    fn advance(&mut self, until: u64, pins: &mut dyn Pins) {
        let (start, mut quiet) = (self.cycle, 0);
        while self.failed.is_none() && (self.active() & !quiet != 0 || self.late.is_some()) {
            match self.next_cycle() {
                Some(next) if next < until => self.cycle = next,
                _ => break,
            }
            if self.late_take(self.cycle) {
                quiet = 0;
            }
            let (changed, executed) = self.step(pins);
            if changed {
                quiet = 0;
            } else if self.cycle > start + SETTLE {
                quiet |= executed;
            }
        }
        if self.failed.is_none() {
            self.cycle = self.cycle.max(until);
        }
    }

    /// The state machines that may do something: those enabled, those with an
    /// instruction written to SMx_INSTR, and those that OUT_STICKY has write
    /// the pins.
    fn active(&self) -> u8 {
        let sms = self.sms.iter().enumerate();
        let forced = sms.filter(|(_, sm)| sm.forced.is_some() || sm.is_sticky());
        forced.fold(self.enabled, |active, (index, _)| active | 1 << index)
    }

    /// The first cycle from [`Pio::cycle`] on in which a state machine
    /// executes, as its clock divider pulses or it has an instruction written
    /// to SMx_INSTR, or in which they see a late write.
    fn next_cycle(&mut self) -> Option<u64> {
        let (active, cycle) = (self.active(), self.cycle);
        let executing = (0..4).filter(|index| active >> index & 1 != 0);
        let executing = executing.map(|index| match self.sms[index].forced {
            Some(_) => cycle,
            None => self.dividers[index].next(cycle, self.sms[index].clkdiv),
        });
        executing.chain(self.late.map(|late| late.from.max(cycle))).min()
    }

    /// Have the state machines see a late write if they do by `cycle`, and say
    /// whether there was one.
    fn late_take(&mut self, cycle: u64) -> bool {
        let Some(Late { from, offset, value }) = self.late.take_if(|late| late.from <= cycle)
        else {
            return false;
        };
        if let Some((index, _)) = sm_register(offset) {
            // The divider runs on from where it is, with the new divisor from
            // its next pulse.
            let sm = &mut self.sms[index];
            self.dividers[index].next(from, sm.clkdiv);
            sm.clkdiv = value;
            return true;
        }
        self.enabled = (value & 0xF) as u8;
        for (index, sm) in self.sms.iter_mut().enumerate() {
            if value >> (4 + index) & 1 != 0 {
                sm.restart();
            }
        }
        true
    }

    /// Have the state machines see a write of `value` to the register at
    /// `offset` from the cycle after `cycle`. One that they do not see yet,
    /// written in the same cycle, is seen at once.
    fn late_write(&mut self, offset: u32, value: u32, cycle: u64) {
        self.late_take(u64::MAX);
        self.late = Some(Late { from: cycle + 1, offset, value });
    }

    /// The write of the register at `offset` that the state machines do not see
    /// yet.
    fn late_at(&self, offset: u32) -> Option<u32> {
        self.late.filter(|late| late.offset == offset).map(|late| late.value)
    }

    /// Execute one cycle, and say whether it changed anything.
    ///
    /// "For each GPIO, PIO collates the writes from all four state
    /// machines, and applies the write from the highest-numbered state
    /// machine", and "If no state machine asserts a write to a GPIO's level
    /// or direction, the value does not change" (section 3.5.6.1). "When a
    /// flag is both set and cleared on the same cycle, the set takes
    /// precedence and the clear is ignored" (section 3.2.7).
    ///
    /// Only the state machines whose clock divider pulses in the cycle
    /// execute: "The state machine is completely idle on cycles where clock
    /// enable is low" (section 3.5.5). An instruction written to SMx_INSTR does
    /// not wait for that, as measured on an RP2040 B1. Returns whether the
    /// cycle changed anything, and which state machines executed.
    fn step(&mut self, pins: &mut dyn Pins) -> (bool, u8) {
        let before = (self.sms, self.irq, self.out, self.oe, self.fdebug);
        let (cycle, mut executed) = (self.cycle, 0);
        let mut env = Env {
            instructions: &self.instructions,
            irq: self.irq,
            bypass: self.bypass,
            cycle: self.cycle,
            pins,
        };
        let (mut set, mut clear) = (0, 0);
        for (index, sm) in self.sms.iter_mut().enumerate() {
            let pulse = self.dividers[index].pulses(cycle, sm.clkdiv);
            if !pulse && sm.forced.is_none() {
                continue;
            }
            executed |= 1 << index;
            match sm.step(self.enabled >> index & 1 != 0, pulse, &mut env) {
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
        (before != (self.sms, self.irq, self.out, self.oe, self.fdebug), executed)
    }

    /// The edge at which the block next changes its pins or its
    /// interrupts, if nothing else happens first, and the pins it reads
    /// until then. See [`Pio::advance`].
    fn next_change(&self, nets: &Nets, clock: &Clock, pads: &[Pad]) -> (Option<u64>, u32) {
        if self.failed.is_some() {
            return (None, 0);
        }
        let mut pins = Lookahead { nets, clock, pads, read: 0 };
        let mut ahead = self.clone();
        let (start, mut quiet) = (ahead.cycle, 0);
        for _ in 0..LOOKAHEAD {
            if ahead.active() & !quiet == 0 && ahead.late.is_none() {
                return (None, pins.read);
            }
            let Some(next) = ahead.next_cycle() else {
                return (None, pins.read);
            };
            ahead.cycle = next;
            if ahead.late_take(next) {
                quiet = 0;
            }
            let outputs = (ahead.out, ahead.oe, ahead.lines(), ahead.words());
            let (changed, executed) = ahead.step(&mut pins);
            // A failure, at the edge after it, for the block to meet it.
            let now = (ahead.out, ahead.oe, ahead.lines(), ahead.words());
            if ahead.failed.is_some() || now != outputs {
                return (Some(ahead.cycle), pins.read);
            }
            if changed {
                quiet = 0;
            } else if ahead.cycle > start + SETTLE {
                quiet |= executed;
            }
        }
        (Some(ahead.cycle), pins.read)
    }

    /// INTR: the IRQ flags 0 to 3, TX FIFOs not full and RX FIFOs not
    /// empty (table 408).
    fn intr(&self) -> u32 {
        let fstat = self.fstat();
        u32::from(self.irq & 0xF) << 8 | (!fstat >> 16 & 0xF) << 4 | (!fstat >> 8 & 0xF)
    }

    /// IRQ0_INTS or IRQ1_INTS: "Interrupt status after masking & forcing"
    /// (tables 411 and 414).
    fn ints(&self, line: usize) -> u32 {
        self.intr() & self.inte[line] | self.intf[line]
    }

    /// The interrupts the block requests, one bit per number: IRQ_0 and
    /// IRQ_1 while their INTS is not 0.
    fn lines(&self) -> u32 {
        if self.inte == [0; 2] && self.intf == [0; 2] {
            return 0;
        }
        let lines = (0..2).filter(|&line| self.ints(line) != 0);
        lines.fold(0, |lines, line| lines | 1 << self.interrupts[line])
    }

    /// Request the block's interrupts as they are at the edge `cycle`, from the
    /// second edge after it.
    fn request(&mut self, cycle: u64) {
        let lines = self.lines();
        self.requests.set(cycle + 1, lines);
    }

    /// Drive the block's outputs, its DREQs included.
    fn publish(&mut self, cx: &mut BusCx) {
        self.outputs.drive(self.out, self.oe, cx);
        let words = self.words();
        for (index, dreq) in self.dreqs.iter().enumerate() {
            if words[index] != self.offered[index] {
                dreq.offer(words[index], cx);
            }
        }
        self.offered = words;
    }

    /// What the DREQs carry: the words each TX FIFO has room for, and
    /// then those each RX FIFO holds.
    fn words(&self) -> [usize; 8] {
        std::array::from_fn(|index| {
            let sm = &self.sms[index % 4];
            match index {
                0..4 => sm.depths().0 - sm.tx.len(),
                _ => sm.rx.len(),
            }
        })
    }

    /// Refuse a core's access to the FIFO with the DREQ `dreq` while a busy
    /// DMA channel is paced by it: "the user must not access a FIFO which
    /// is currently being serviced by the DMA" (RP2040-datasheet build
    /// 4c5ccacb2c2f section 2.5.3.2).
    fn check_served(&self, dreq: usize, cx: &BusCx) -> Result<(), Refused> {
        if !cx.outside() && self.dreqs[dreq].served(cx.nets) {
            return Err(Refused::Unmodelled("a core's access to a PIO FIFO that the DMA serves"));
        }
        Ok(())
    }

    /// FSTAT: a FIFO of no depth, the other of a joined pair, is "both
    /// full and empty" (table 392).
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
}

impl Pins for Sampled<'_, '_> {
    fn sample(&mut self, pin: u32, edge: u64) -> bool {
        let time = just_before(self.cx.clock, edge);
        let pad = self.cx.shared::<Shared>().bank0[pin as usize];
        pad.input_at(self.by, time, self.cx)
    }
}

/// The pins as [`Pio::next_change`] sees them ahead: as they are now, for
/// times to come. It notes which it reads.
struct Lookahead<'a> {
    nets: &'a Nets,
    clock: &'a Clock,
    pads: &'a [Pad],
    read: u32,
}

impl Pins for Lookahead<'_> {
    fn sample(&mut self, pin: u32, edge: u64) -> bool {
        self.read |= 1 << pin;
        let pad = &self.pads[pin as usize];
        let time = just_before(self.clock, edge);
        pad.input_enabled() && self.nets.reading_at(pad.reads, time) == Level::High
    }
}

/// The time just before the clock edge `edge`, when a flip-flop samples.
pub(crate) fn just_before(clock: &Clock, edge: u64) -> Time {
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
            let pads = &bus.shared::<Shared>().bank0;
            let (next, read) = pio.block.next_change(bus.nets, bus.clock, pads);
            let next = next.into_iter().chain(pio.block.requests.coming(bus.cycle)).min();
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
            CTRL => Ok(self.late_at(CTRL).map_or(u32::from(self.enabled), |value| value & 0xF)),
            FSTAT => Ok(self.fstat()),
            FDEBUG => Ok(self.fdebug),
            FLEVEL => Ok(self.flevel()),
            TXF0..RXF0 => Err(Refused::Unmodelled("a read of the write-only TXFn")),
            RXF0..IRQ => {
                let index = ((offset - RXF0) / 4) as usize;
                self.check_served(4 + index, cx)?;
                // "The data returned to the system on a read from an empty
                // FIFO is undefined" (table 382).
                let word = self.sms[index].rx.pop().ok_or(Refused::Unmodelled(
                    "a read of RXFn with the RX FIFO empty, whose data is undefined",
                ))?;
                self.sms[index].rx_read = Some(cx.cycle);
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
            INTR => Ok(self.intr()),
            IRQ0_INTE => Ok(self.inte[0]),
            IRQ0_INTF => Ok(self.intf[0]),
            IRQ0_INTS => Ok(self.ints(0)),
            IRQ1_INTE => Ok(self.inte[1]),
            IRQ1_INTF => Ok(self.intf[1]),
            IRQ1_INTS => Ok(self.ints(1)),
            _ => {
                let (index, register) = sm_register(offset).ok_or(Refused::NoModel)?;
                let sm = &self.sms[index];
                match register {
                    CLKDIV => Ok(self.late_at(offset).unwrap_or(sm.clkdiv)),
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
                self.late_write(CTRL, value, cx.cycle);
                for (index, divider) in self.dividers.iter_mut().enumerate() {
                    if value >> (8 + index) & 1 != 0 {
                        *divider = Divider::restarted(cx.cycle + 1);
                    }
                }
            }
            FDEBUG => self.fdebug &= !(value & 0x0F0F_0F0F),
            TXF0..RXF0 => {
                // "Attempting to write to a full FIFO has no effect on the
                // FIFO state or contents, and sets the sticky
                // FDEBUG_TXOVER error flag for this FIFO" (table 381).
                let index = ((offset - TXF0) / 4) as usize;
                self.check_served(index, cx)?;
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
            IRQ0_INTE => self.inte[0] = value & INT_BITS,
            IRQ0_INTF => self.intf[0] = value & INT_BITS,
            IRQ1_INTE => self.inte[1] = value & INT_BITS,
            IRQ1_INTF => self.intf[1] = value & INT_BITS,
            FSTAT
            | FLEVEL
            | RXF0..IRQ
            | DBG_PADOUT
            | DBG_PADOE
            | DBG_CFGINFO
            | INTR
            | IRQ0_INTS
            | IRQ1_INTS => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ => {
                let (index, register) = sm_register(offset).ok_or(Refused::NoModel)?;
                let sm = &mut self.sms[index];
                match register {
                    CLKDIV => {
                        // "If INT is 0, FRAC must also be 0" (table 390).
                        if value >> 16 == 0 && value >> 8 & 0xFF != 0 {
                            return Err(Refused::Unmodelled(
                                "a clock divider with INT 0 and FRAC not 0",
                            ));
                        }
                        self.late_write(offset, value & CLKDIV_BITS, cx.cycle);
                    }
                    EXECCTRL => sm.execctrl = value & EXECCTRL_BITS,
                    SHIFTCTRL => {
                        // "FIFOs are flushed when this bit is changed"
                        // (table 392).
                        if (sm.shiftctrl ^ value) & (FJOIN_RX | FJOIN_TX) != 0 {
                            (sm.tx, sm.rx) = Default::default();
                        }
                        sm.shiftctrl = value & SHIFTCTRL_BITS;
                    }
                    ADDR => return Err(Refused::Unmodelled("a write to a read-only register")),
                    INSTR => sm.forced = Some(value as u16),
                    PINCTRL => {
                        // SIDESET_COUNT has a "maximum of 5", SET_COUNT is
                        // "In the range 0 to 5 inclusive", and OUT_COUNT
                        // "0 to 32" (table 395).
                        if value >> 29 > 5 || value >> 26 & 7 > 5 || value >> 20 & 0x3F > 32 {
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

    /// The dividers restart with the block, and its interrupts change
    /// when it is next looked at.
    fn clears(&self, offset: u32) -> u32 {
        match offset {
            FDEBUG | IRQ => !0,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        *self = Pio {
            offered: self.offered,
            cycle: self.cycle,
            dividers: [Divider::restarted(self.cycle); 4],
            requests: self.requests,
            ..Pio::new(self.index, self.outputs, self.dreqs, self.interrupts)
        };
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle))
    }
}
