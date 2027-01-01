//! A programmable I/O block, PIO0 or PIO1: RP2040 datasheet chapter 3.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers of a block are [`Pio`], with its four state machines ([`sm`]) in
//! its [`state`], and what happens over time is [`run`].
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
mod state;
#[cfg(all(test, feature = "rp2040"))]
mod tests;

use clkdiv::Divider;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{self, Clock, Time, first};
use sm::{DEPTH, FJOIN_RX, FJOIN_TX, INSTRUCTIONS, Pins};
pub(crate) use state::RESET_WORDS;
use state::{LateWrite, State, advance, next_change};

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

/// A PIO block's output levels and output enables for the GPIOs: nets
/// inside the chip, and the block's drivers on them.
#[derive(Clone, Copy)]
pub(crate) struct Outputs<const GPIOS: usize> {
    out: [(NetId, DriverId); GPIOS],
    oe: [(NetId, DriverId); GPIOS],
}

impl<const GPIOS: usize> Outputs<GPIOS> {
    /// The outputs of PIO`block`, low as after reset.
    pub(crate) fn new(sim: &mut sim::Builder, block: usize) -> Self {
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

    /// Drive the levels and the enables `now`, a bit for each GPIO, where they
    /// differ from those `driven` before.
    fn drive(&self, driven: [u64; 2], now: [u64; 2], cx: &mut BusCx) {
        for (nets, (driven, now)) in
            [&self.out, &self.oe].into_iter().zip(driven.into_iter().zip(now))
        {
            for (pin, &(_, driver)) in nets.iter().enumerate() {
                if (driven ^ now) >> pin & 1 != 0 {
                    cx.drive(driver, if now >> pin & 1 != 0 { Drive::High } else { Drive::Low });
                }
            }
        }
    }
}

/// The registers of a PIO block.
#[derive(Clone)]
pub(crate) struct Pio<const GPIOS: usize> {
    state: State,
    outputs: Outputs<GPIOS>,
    /// The output levels and output enables the GPIOs were last driven with.
    /// The nets show a drive only once the access is over, so they cannot say.
    driven: [u64; 2],
    /// The DREQs of the TX FIFOs and then of the RX FIFOs.
    dreqs: [Dreq; 8],
    /// The words the DREQs were last driven with.
    offered: [usize; 8],
    /// The numbers of the block's interrupts, IRQ_0 and IRQ_1, among the
    /// chip's.
    interrupts: [u32; 2],
    requests: Requests,
}

impl<const GPIOS: usize> Pio<GPIOS> {
    /// The block called `name` as after reset, with `outputs`, the DREQs
    /// `dreqs` of its TX FIFOs and then its RX FIFOs, and the interrupts
    /// `interrupts`, IRQ_0 and IRQ_1.
    pub(crate) fn new(
        name: &'static str,
        outputs: Outputs<GPIOS>,
        dreqs: [Dreq; 8],
        interrupts: [u32; 2],
    ) -> Self {
        Pio {
            state: State::new(name, 0),
            outputs,
            driven: [0; 2],
            dreqs,
            offered: RESET_WORDS,
            interrupts,
            requests: Requests::default(),
        }
    }

    /// Refuse an access once a state machine met something without a model.
    fn check(&self) -> Result<(), Refused> {
        self.state.failed.map_or(Ok(()), |what| Err(Refused::Unmodelled(what)))
    }

    /// Request the block's interrupts as they are at the edge `cycle`, from the
    /// second edge after it.
    fn request(&mut self, cycle: u64) {
        let lines = self.state.lines();
        let line = |index: usize| u32::from(lines >> index & 1) << self.interrupts[index];
        self.requests.set(cycle + 1, line(0) | line(1));
    }

    /// Drive the block's outputs, its DREQs included.
    fn publish(&mut self, cx: &mut BusCx) {
        let now = [self.state.out, self.state.oe].map(u64::from);
        if now != self.driven {
            self.outputs.drive(self.driven, now, cx);
            self.driven = now;
        }
        let words = self.state.words();
        for (index, dreq) in self.dreqs.iter().enumerate() {
            if words[index] != self.offered[index] {
                dreq.offer(words[index], cx);
            }
        }
        self.offered = words;
    }
}

/// Refuse a core's access to the FIFO with the DREQ `dreq` while a busy
/// DMA channel is paced by it: "the user must not access a FIFO which
/// is currently being serviced by the DMA" (RP2040-datasheet build
/// 4c5ccacb2c2f section 2.5.3.2).
fn check_served(dreq: &Dreq, cx: &BusCx) -> Result<(), Refused> {
    if !cx.outside() && dreq.served(cx.nets) {
        return Err(Refused::Unmodelled("a core's access to a PIO FIFO that the DMA serves"));
    }
    Ok(())
}

/// The pins as a state machine sees them while it catches up: from the
/// nets' histories, with the findings of a read.
struct Sampled<'a, 'b> {
    cx: &'a mut BusCx<'b>,
}

impl Pins for Sampled<'_, '_> {
    fn sample(&mut self, by: &'static str, pin: u32, edge: u64) -> bool {
        let Some(&pad) = self.cx.shared::<Shared>().bank0.get(pin as usize) else { return false };
        let time = just_before(self.cx.clock, edge);
        pad.input_at(by, time, self.cx)
    }
}

/// The pins as [`next_change`] sees them ahead: as they are now, for
/// times to come. It notes which it reads.
struct Lookahead<'a> {
    nets: &'a Nets,
    clock: &'a Clock,
    pads: &'a [Pad],
    read: u64,
}

impl Pins for Lookahead<'_> {
    fn sample(&mut self, _: &'static str, pin: u32, edge: u64) -> bool {
        let Some(pad) = self.pads.get(pin as usize) else { return false };
        self.read |= 1 << pin;
        let time = just_before(self.clock, edge);
        pad.input_enabled() && self.nets.reading_at(pad.reads, time) == Level::High
    }
}

/// The time just before the clock edge `edge`, when a flip-flop samples.
pub(crate) fn just_before(clock: &Clock, edge: u64) -> Time {
    Time::from_ps(clock.time_of_edge(edge).as_ps().saturating_sub(1))
}

/// The `N` PIO blocks of a chip that see each other's IRQ flags, as one
/// peripheral, which executes them together.
#[derive(Clone)]
pub(crate) struct Blocks<const N: usize, const GPIOS: usize>(pub [Bus<Pio<GPIOS>>; N]);

impl<const N: usize, const GPIOS: usize> Blocks<N, GPIOS> {
    /// The block with a register at `address`.
    fn of(&mut self, address: u32) -> &mut Bus<Pio<GPIOS>> {
        let found = self.0.iter_mut().rfind(|bus| bus.names.base() <= address);
        found.expect("an access is to one of the blocks")
    }

    /// Execute the cycles before `cx.cycle`, and have the pins driven as
    /// the blocks say.
    fn catch_up(&mut self, cx: &mut BusCx) {
        let (until, mut pins) = (cx.cycle, Sampled { cx: &mut *cx });
        let mut states = self.0.each_mut().map(|bus| &mut bus.block.state);
        advance(&mut states, until, &mut pins);
        for bus in &mut self.0 {
            bus.block.publish(cx);
            bus.block.request(cx.cycle);
        }
    }

    /// The edge at which a block next changes its pins, its interrupts or what
    /// it requests, if nothing else happens first, and the nets of the pins
    /// they read until then.
    fn next_change(&self, cx: &BusCx) -> (Option<u64>, Vec<NetId>) {
        let pads = &cx.shared::<Shared>().bank0;
        let mut pins = Lookahead { nets: cx.nets, clock: cx.clock, pads, read: 0 };
        let next = next_change(self.0.each_ref().map(|bus| &bus.block.state), &mut pins);
        let coming = self.0.iter().filter_map(|bus| bus.block.requests.coming(cx.cycle));
        let next = coming.chain(next).min();
        let read = pads.iter().enumerate().filter(|(pin, _)| pins.read >> pin & 1 != 0);
        (next, read.map(|(_, pad)| pad.net).collect())
    }
}

impl<const N: usize, const GPIOS: usize> MemoryMapped for Blocks<N, GPIOS> {
    fn read(&mut self, address: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.of(address).clock_check(cx).is_ok() {
            self.catch_up(cx);
        }
        self.of(address).read(address, size, cx)
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.of(address).clock_check(cx).is_ok() {
            self.catch_up(cx);
        }
        self.of(address).write(address, size, value, cx)
    }
}

impl<const N: usize, const GPIOS: usize> Registers for Blocks<N, GPIOS> {
    fn interrupts(&self, cycle: u64) -> u64 {
        self.0.iter().fold(0, |lines, bus| lines | u64::from(bus.block.requests.at(cycle)))
    }

    /// RESETS puts some of the blocks into reset. The others go on, and drive
    /// what they did.
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        for (bus, initial) in self.0.iter_mut().zip(&initial.0) {
            if bus.in_reset(cx) {
                bus.clone_from(initial);
            } else {
                (bus.block.driven, bus.block.offered) = ([0; 2], RESET_WORDS);
                bus.block.publish(cx);
            }
        }
        Ok(())
    }

    /// A clock that runs again. The function looks at the pins, as after a
    /// write.
    fn signal(&mut self, _: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// Run the state machines, for as long as the chip runs: drive the pins
/// when they change, and look ahead again whenever a register is written
/// or a pin the state machines read changes.
pub(crate) async fn run<const N: usize, const GPIOS: usize>(cx: Cx<Blocks<N, GPIOS>>) {
    loop {
        // A failure waits for the next access to the registers.
        let (next, inputs) = cx.access(|blocks, bus| {
            blocks.catch_up(bus);
            blocks.next_change(bus)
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

impl<const GPIOS: usize> Block for Pio<GPIOS> {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.check()?;
        let state = &mut self.state;
        match offset {
            CTRL => Ok(u32::from(state.enabled())),
            FSTAT => Ok(state.fstat()),
            FDEBUG => Ok(state.fdebug),
            FLEVEL => Ok(state.flevel()),
            TXF0..RXF0 => Err(Refused::Unmodelled("a read of the write-only TXFn")),
            RXF0..IRQ => {
                let index = ((offset - RXF0) / 4) as usize;
                check_served(&self.dreqs[4 + index], cx)?;
                // "The data returned to the system on a read from an empty
                // FIFO is undefined" (table 382).
                let word = state.sms[index].rx.pop().ok_or(Refused::Unmodelled(
                    "a read of RXFn with the RX FIFO empty, whose data is undefined",
                ))?;
                state.sms[index].rx_read = Some(cx.cycle);
                // A state machine may wait for the room.
                cx.wake();
                Ok(word)
            }
            IRQ => Ok(u32::from(state.irq)),
            IRQ_FORCE => Err(Refused::Unmodelled("a read of the write-only IRQ_FORCE")),
            INPUT_SYNC_BYPASS => Ok(state.bypass),
            DBG_PADOUT => Ok(state.out),
            DBG_PADOE => Ok(state.oe),
            DBG_CFGINFO => Ok(CFGINFO),
            INSTR_MEM0..SM0_CLKDIV => {
                Err(Refused::Unmodelled("a read of the write-only instruction memory"))
            }
            INTR => Ok(state.intr()),
            IRQ0_INTE => Ok(state.inte[0]),
            IRQ0_INTF => Ok(state.intf[0]),
            IRQ0_INTS => Ok(state.ints(0)),
            IRQ1_INTE => Ok(state.inte[1]),
            IRQ1_INTF => Ok(state.intf[1]),
            IRQ1_INTS => Ok(state.ints(1)),
            _ => {
                let (index, register) = sm_register(offset).ok_or(Refused::NoModel)?;
                let sm = &state.sms[index];
                match register {
                    CLKDIV => Ok(state.clkdiv(index)),
                    EXECCTRL => Ok(sm.execctrl | if sm.exec_stalled { EXEC_STALLED } else { 0 }),
                    SHIFTCTRL => Ok(sm.shiftctrl),
                    ADDR => Ok(u32::from(sm.pc)),
                    // "Read to see the instruction currently addressed by
                    // state machine 0's program counter" (table 376).
                    INSTR => Ok(u32::from(state.instructions[usize::from(sm.pc)])),
                    PINCTRL => Ok(sm.pinctrl),
                    _ => Err(Refused::NoModel),
                }
            }
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.check()?;
        let state = &mut self.state;
        match offset {
            CTRL => {
                let (enabled, restarted) = ((value & 0xF) as u8, (value >> 4 & 0xF) as u8);
                state.late_write(LateWrite::Ctrl { enabled, restarted }, cx.cycle);
                for (index, divider) in state.dividers.iter_mut().enumerate() {
                    if value >> (8 + index) & 1 != 0 {
                        *divider = Divider::restarted(cx.cycle + 1);
                    }
                }
            }
            FDEBUG => state.fdebug &= !(value & 0x0F0F_0F0F),
            TXF0..RXF0 => {
                // "Attempting to write to a full FIFO has no effect on the
                // FIFO state or contents, and sets the sticky
                // FDEBUG_TXOVER error flag for this FIFO" (table 381).
                let index = ((offset - TXF0) / 4) as usize;
                check_served(&self.dreqs[index], cx)?;
                let sm = &mut state.sms[index];
                if sm.tx.len() == sm.depths().0 {
                    state.fdebug |= 1 << (16 + index);
                } else {
                    sm.tx.push(value);
                }
            }
            IRQ => state.irq &= !(value as u8),
            IRQ_FORCE => state.irq |= value as u8,
            INPUT_SYNC_BYPASS => state.bypass = value,
            INSTR_MEM0..SM0_CLKDIV => {
                state.instructions[((offset - INSTR_MEM0) / 4) as usize] = value as u16;
            }
            IRQ0_INTE => state.inte[0] = value & INT_BITS,
            IRQ0_INTF => state.intf[0] = value & INT_BITS,
            IRQ1_INTE => state.inte[1] = value & INT_BITS,
            IRQ1_INTF => state.intf[1] = value & INT_BITS,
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
                let sm = &mut state.sms[index];
                match register {
                    CLKDIV => {
                        // "If INT is 0, FRAC must also be 0" (table 390).
                        if value >> 16 == 0 && value >> 8 & 0xFF != 0 {
                            return Err(Refused::Unmodelled(
                                "a clock divider with INT 0 and FRAC not 0",
                            ));
                        }
                        let value = value & CLKDIV_BITS;
                        state.late_write(LateWrite::Clkdiv { index, value }, cx.cycle);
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
        self.state = State::new(self.state.name, self.state.cycle);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle))
    }
}
