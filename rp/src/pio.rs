//! The programmable I/O blocks: RP2040 datasheet chapter 3, and RP2350
//! datasheet chapter 11. Without another word, sections and tables are the
//! RP2040's.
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
//! The RP2350 has three blocks of [`Version::V1`], and PIO2 is function 8
//! (table 678 of its datasheet). Its section 11.1.1 has what that adds, all of
//! which is modelled: IRQ flags of the neighbouring blocks, which IRQ, WAIT and
//! MOV from STATUS reach, and all eight in INTR, the operations of CTRL on the
//! neighbours, GPIOBASE, IN_COUNT, WAIT JMPPIN, MOV PINDIRS, and the random
//! access to the entries of an RX FIFO. So its blocks are one peripheral,
//! [`Blocks`], which executes them in step. A block that is open to Non-secure
//! code is cut off from one that is not, and here all are Secure, as ACCESSCTRL
//! has no model of another setting.
//!
//! Not modelled, and faults: the reserved encodings of the instructions,
//! what the datasheet leaves undefined or open, such as a MOV from the OSR
//! with autopull or a clock divider with INT 0 and FRAC not 0, and the
//! forced instructions whose outcome it leaves open: one written during a
//! delay, while the instruction latch has one of OUT EXEC or MOV EXEC, or to a
//! disabled state machine where it stalls. A state machine that meets one of
//! those stops its block, and the next access to the block's registers faults.
//! A core's access to a FIFO whose DREQ paces a busy DMA channel faults too. So
//! do the IRQ flags of a neighbour that is held in reset or has stopped.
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
//! are requested from the third edge after it, as measured on an RP2040 B1.
//!
//! The state machines catch up when a register is accessed, and [`run`]
//! works out ahead when the pins or the interrupts next change and waits
//! until then, for a write or for a change of a pin the state machines
//! read. A state machine that waits in the same state, such as a stalled
//! PULL, is skipped over rather than executed for every cycle, and so are
//! the cycles in which no divider pulses.
//!
//! The RP2350's datasheet has the same in section 11.5.6. Nobody has measured
//! these cycles on an RP2350, and the model gives it the RP2040's. Only the
//! DMA sees a change of a FIFO a cycle earlier, as section 11.1.1 says.
// TODO: check on the RP2350 whether a block lets go of the GPIOs that a change
// of GPIOBASE leaves out.

mod clkdiv;
mod sm;
mod state;
#[cfg(all(test, any(feature = "rp2040", feature = "rp2350")))]
mod tests;

use clkdiv::Divider;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{self, Clock, Time, first};
use sm::{DEPTH, INSTRUCTIONS, Pins};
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
/// 414), and in version 1 (RP2350 datasheet, table 1071).
const INT_BITS: u32 = 0xFFF;
const INT_BITS_V1: u32 = 0xFFFF;
/// RXF0_PUTGET0 and GPIOBASE of version 1, which has INTR and those after it
/// further up by [`MOVED`] (RP2350 datasheet, table 1037).
const RXF0_PUTGET0: u32 = 0x128;
const GPIOBASE: u32 = 0x168;
const INTR_V1: u32 = 0x16C;
const MOVED: u32 = INTR_V1 - INTR;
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
///
/// The RP2350's are the same, from sections 11.2.2, 11.1 and 11.2.4.4 of its
/// datasheet, with 1 as the VERSION (table 1049).
const CFGINFO: u32 = (INSTRUCTIONS as u32) << 16 | 4 << 8 | DEPTH as u32;
const VERSION_1: u32 = 1 << 28;

/// The registers up to INTR, which both versions have at the same offsets.
const COMMON: [Modelled; 74] = [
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

/// The interrupts' registers, which are `moved` up from where version 0 has
/// them.
const fn interrupts(moved: u32) -> [Modelled; 7] {
    [
        Modelled { name: "INTR", offset: INTR + moved, reset: Some(INTR_RESET) },
        Modelled { name: "IRQ0_INTE", offset: IRQ0_INTE + moved, reset: Some(0) },
        Modelled { name: "IRQ0_INTF", offset: IRQ0_INTF + moved, reset: Some(0) },
        Modelled { name: "IRQ0_INTS", offset: IRQ0_INTS + moved, reset: Some(0) },
        Modelled { name: "IRQ1_INTE", offset: IRQ1_INTE + moved, reset: Some(0) },
        Modelled { name: "IRQ1_INTF", offset: IRQ1_INTF + moved, reset: Some(0) },
        Modelled { name: "IRQ1_INTS", offset: IRQ1_INTS + moved, reset: Some(0) },
    ]
}

/// The registers that version 1 adds (RP2350 datasheet, table 1037).
#[cfg(feature = "rp2350")]
const ADDED: [Modelled; 17] = [
    Modelled { name: "RXF0_PUTGET0", offset: 0x128, reset: None },
    Modelled { name: "RXF0_PUTGET1", offset: 0x12c, reset: None },
    Modelled { name: "RXF0_PUTGET2", offset: 0x130, reset: None },
    Modelled { name: "RXF0_PUTGET3", offset: 0x134, reset: None },
    Modelled { name: "RXF1_PUTGET0", offset: 0x138, reset: None },
    Modelled { name: "RXF1_PUTGET1", offset: 0x13c, reset: None },
    Modelled { name: "RXF1_PUTGET2", offset: 0x140, reset: None },
    Modelled { name: "RXF1_PUTGET3", offset: 0x144, reset: None },
    Modelled { name: "RXF2_PUTGET0", offset: 0x148, reset: None },
    Modelled { name: "RXF2_PUTGET1", offset: 0x14c, reset: None },
    Modelled { name: "RXF2_PUTGET2", offset: 0x150, reset: None },
    Modelled { name: "RXF2_PUTGET3", offset: 0x154, reset: None },
    Modelled { name: "RXF3_PUTGET0", offset: 0x158, reset: None },
    Modelled { name: "RXF3_PUTGET1", offset: 0x15c, reset: None },
    Modelled { name: "RXF3_PUTGET2", offset: 0x160, reset: None },
    Modelled { name: "RXF3_PUTGET3", offset: 0x164, reset: None },
    Modelled { name: "GPIOBASE", offset: 0x168, reset: Some(0) },
];

/// The registers of a version that has `added`, its interrupts' ones `moved` up
/// and `cfginfo` in DBG_CFGINFO.
const fn registers<const N: usize>(added: &[Modelled], moved: u32, cfginfo: u32) -> [Modelled; N] {
    let mut all = [COMMON[0]; N];
    let (lists, mut list, mut count): ([&[Modelled]; 3], _, _) =
        ([&COMMON, added, &interrupts(moved)], 0, 0);
    while list < lists.len() {
        let mut index = 0;
        while index < lists[list].len() {
            all[count] = lists[list][index];
            if all[count].offset == DBG_CFGINFO {
                all[count].reset = Some(cfginfo);
            }
            (index, count) = (index + 1, count + 1);
        }
        list += 1;
    }
    assert!(count == N);
    all
}

/// The registers of the RP2040's PIO blocks that have a model: all of them.
#[cfg(feature = "rp2040")]
pub(crate) const REGISTERS: &[Modelled] = &registers::<{ COMMON.len() + 7 }>(&[], 0, CFGINFO);

/// Those of the RP2350's: all of them too.
#[cfg(feature = "rp2350")]
pub(crate) const RP2350_REGISTERS: &[Modelled] =
    &registers::<{ COMMON.len() + ADDED.len() + 7 }>(&ADDED, MOVED, CFGINFO | VERSION_1);

// The bits of SMx_EXECCTRL and SMx_SHIFTCTRL that are not reserved, and
// EXEC_STALLED (tables 391 and 392).
const EXEC_STALLED: u32 = 1 << 31;
const EXECCTRL_BITS: u32 = 0x7FFF_FF9F;
const SHIFTCTRL_BITS: u32 = 0xFFFF_0000;
// And in version 1 (RP2350 datasheet, tables 1052 and 1053).
const EXECCTRL_BITS_V1: u32 = 0x7FFF_FFFF;
const SHIFTCTRL_BITS_V1: u32 = 0xFFFF_C01F;
// The fields of CTRL for the neighbouring blocks (RP2350 datasheet, table
// 1038).
const NEXTPREV_CLKDIV_RESTART: u32 = 1 << 26;
const NEXTPREV_SM_DISABLE: u32 = 1 << 25;
const NEXTPREV_SM_ENABLE: u32 = 1 << 24;
const NEXT_PIO_MASK: u32 = 20;
const PREV_PIO_MASK: u32 = 16;
const CLKDIV_BITS: u32 = 0xFFFF_FF00;

/// The version of the PIO hardware, as VERSION of DBG_CFGINFO gives it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Version {
    /// The RP2040's.
    V0,
    /// The RP2350's.
    V1,
}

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

/// The DREQs of PIO`block`, as after reset: of its TX FIFOs and then of its RX
/// FIFOs. Those of version 1 show a change of the FIFO a cycle earlier (RP2350
/// datasheet, section 11.1.1).
pub(crate) fn dreqs(sim: &mut sim::Builder, block: usize, version: Version) -> [Dreq; 8] {
    std::array::from_fn(|fifo| {
        let (kind, sm) = (["TX", "RX"][fifo / 4], fifo % 4);
        let name = format!("DREQ_PIO{block}_{kind}{sm}");
        let dreq = Dreq::new(sim, &name, RESET_WORDS[fifo]);
        version.pick(dreq, dreq.with_at_once(block, fifo))
    })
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
    /// The edge of the latest write of an INTE or INTF.
    masked_at: Option<u64>,
    /// What the latest write of CTRL asks of the neighbouring blocks, until
    /// [`Blocks`] has done it.
    for_others: u32,
}

impl<const GPIOS: usize> Pio<GPIOS> {
    /// The block called `name`, of the version `version`, as after reset, with
    /// `outputs`, the DREQs `dreqs` of its TX FIFOs and then its RX FIFOs, and
    /// the interrupts `interrupts`, IRQ_0 and IRQ_1.
    pub(crate) fn new(
        (name, version): (&'static str, Version),
        outputs: Outputs<GPIOS>,
        dreqs: [Dreq; 8],
        interrupts: [u32; 2],
    ) -> Self {
        Pio {
            state: State::new(name, version, 0),
            outputs,
            driven: [0; 2],
            dreqs,
            offered: RESET_WORDS,
            interrupts,
            requests: Requests::default(),
            masked_at: None,
            for_others: 0,
        }
    }

    /// Refuse an access once a state machine met something without a model.
    fn check(&self) -> Result<(), Refused> {
        self.state.failed.map_or(Ok(()), |what| Err(Refused::Unmodelled(what)))
    }

    /// Request the block's interrupts as they are at the edge `cycle`, from the
    /// third edge after it. A write of INTF takes one less, as on an RP2040 B1,
    /// and in the model one of INTE too.
    fn request(&mut self, cycle: u64) {
        let lines = self.state.lines();
        let line = |index: usize| u32::from(lines >> index & 1) << self.interrupts[index];
        let passing = if self.masked_at == Some(cycle) { 0 } else { 1 };
        self.requests.raise_late(cycle + 1, line(0) | line(1), passing);
    }

    /// Drive the block's outputs, its DREQs included.
    fn publish(&mut self, cx: &mut BusCx) {
        // A block has 32 pins, from GPIOBASE up. It does not drive the GPIOs
        // outside of them.
        let now = [self.state.out, self.state.oe].map(|pins| u64::from(pins) << self.state.base);
        if now != self.driven {
            self.outputs.drive(self.driven, now, cx);
            self.driven = now;
        }
        let words = self.state.words();
        // The nets wake the DMA, so that nobody else need be polled.
        if let Some((block, _)) = self.dreqs[0].at_once
            && cx.shared::<Shared>().pio_words[block] != words
        {
            cx.shared_mut_unpolled::<Shared>().pio_words[block] = words;
        }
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
        if N > 1 {
            for bus in &mut self.0 {
                bus.block.state.held = bus.in_reset(cx);
            }
        }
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

impl<const N: usize, const GPIOS: usize> Blocks<N, GPIOS> {
    /// Do what a write of CTRL of the block with a register at `address` asks
    /// of its neighbours, at the edge `cycle` as well: "exactly simultaneously
    /// with a write to this PIO block's CTRL register" (RP2350 datasheet, table
    /// 1038).
    ///
    /// The blocks are numbered around: after the last comes the first. One held
    /// in reset is reset again before it executes anything.
    fn neighbours_control(&mut self, address: u32, cycle: u64) {
        let from = self.0.iter().rposition(|bus| bus.names.base() <= address);
        let from = from.expect("an access is to one of the blocks");
        let asked = std::mem::take(&mut self.0[from].block.for_others);
        for (at, mask) in [((from + 1) % N, NEXT_PIO_MASK), ((from + N - 1) % N, PREV_PIO_MASK)] {
            let (state, mask) = (&mut self.0[at].block.state, (asked >> mask & 0xF) as u8);
            // "If both OTHERS_SM_ENABLE and OTHERS_SM_DISABLE are set, the
            // disable takes precedence."
            if asked & NEXTPREV_SM_DISABLE != 0 {
                let enabled = state.enabled() & !mask;
                state.late_write(LateWrite::Ctrl { enabled, restarted: 0 }, cycle);
            } else if asked & NEXTPREV_SM_ENABLE != 0 {
                let enabled = state.enabled() | mask;
                state.late_write(LateWrite::Ctrl { enabled, restarted: 0 }, cycle);
            }
            if asked & NEXTPREV_CLKDIV_RESTART != 0 {
                for index in (0..4).filter(|index| mask >> index & 1 != 0) {
                    state.dividers[index] = Divider::restarted(cycle + 1);
                }
            }
        }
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
        self.of(address).write(address, size, value, cx)?;
        self.neighbours_control(address, cx.cycle);
        Ok(())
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

/// Where a register is.
enum Place {
    /// At the offset in version 0.
    Common(u32),
    /// RXFx_PUTGETy of version 1, with the state machine and the entry.
    Entry(usize, usize),
    /// GPIOBASE of version 1.
    GpioBase,
}

impl Version {
    /// What is at `offset`.
    fn place(self, offset: u32) -> Place {
        match offset {
            _ if self == Version::V0 => Place::Common(offset),
            RXF0_PUTGET0..GPIOBASE => {
                let entry = (offset - RXF0_PUTGET0) as usize / 4;
                Place::Entry(entry / 4, entry % 4)
            }
            GPIOBASE => Place::GpioBase,
            INTR_V1.. => Place::Common(offset - MOVED),
            _ => Place::Common(offset),
        }
    }

    /// `v0` or `v1`, as the version is.
    fn pick<T>(self, v0: T, v1: T) -> T {
        match self {
            Version::V0 => v0,
            Version::V1 => v1,
        }
    }
}

impl State {
    /// Write `value` to the register of the state machine `index` that is at
    /// `register` among those of its own, at the edge `cycle`.
    fn sm_write(
        &mut self,
        index: usize,
        register: u32,
        value: u32,
        cycle: u64,
    ) -> Result<(), Refused> {
        let sm = &mut self.sms[index];
        match register {
            CLKDIV => {
                // "If INT is 0, FRAC must also be 0" (table 390).
                if value >> 16 == 0 && value >> 8 & 0xFF != 0 {
                    return Err(Refused::Unmodelled("a clock divider with INT 0 and FRAC not 0"));
                }
                let value = value & CLKDIV_BITS;
                self.late_write(LateWrite::Clkdiv { index, value }, cycle);
            }
            EXECCTRL => {
                sm.execctrl = value & self.version.pick(EXECCTRL_BITS, EXECCTRL_BITS_V1);
            }
            SHIFTCTRL => {
                let bits = self.version.pick(SHIFTCTRL_BITS, SHIFTCTRL_BITS_V1);
                sm.shiftctrl_write(value & bits).map_err(Refused::Unmodelled)?;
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
        Ok(())
    }
}

impl<const GPIOS: usize> Block for Pio<GPIOS> {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.check()?;
        let state = &mut self.state;
        let offset = match state.version.place(offset) {
            Place::Common(offset) => offset,
            Place::Entry(sm, entry) => {
                return state.sms[sm].entry_get(entry).map_err(Refused::Unmodelled);
            }
            Place::GpioBase => return Ok(state.base),
        };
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
            DBG_CFGINFO => Ok(state.version.pick(CFGINFO, CFGINFO | VERSION_1)),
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
        let int_bits = state.version.pick(INT_BITS, INT_BITS_V1);
        let offset = match state.version.place(offset) {
            Place::Common(offset) => offset,
            Place::Entry(sm, entry) => {
                return state.sms[sm].entry_put(entry, value).map_err(Refused::Unmodelled);
            }
            // "only bit 4 is writable" (RP2350 datasheet, table 1037).
            Place::GpioBase => {
                state.base = value & 1 << 4;
                return Ok(());
            }
        };
        if matches!(offset, IRQ0_INTE | IRQ0_INTF | IRQ1_INTE | IRQ1_INTF) {
            self.masked_at = Some(cx.cycle);
        }
        match offset {
            CTRL => {
                let (enabled, restarted) = ((value & 0xF) as u8, (value >> 4 & 0xF) as u8);
                state.late_write(LateWrite::Ctrl { enabled, restarted }, cx.cycle);
                self.for_others = state.version.pick(0, value);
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
                    sm.tx_push(value);
                }
            }
            IRQ => state.irq &= !(value as u8),
            IRQ_FORCE => state.irq |= value as u8,
            INPUT_SYNC_BYPASS => state.bypass = value,
            INSTR_MEM0..SM0_CLKDIV => {
                state.instructions[((offset - INSTR_MEM0) / 4) as usize] = value as u16;
            }
            IRQ0_INTE => state.inte[0] = value & int_bits,
            IRQ0_INTF => state.intf[0] = value & int_bits,
            IRQ1_INTE => state.inte[1] = value & int_bits,
            IRQ1_INTF => state.intf[1] = value & int_bits,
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
                state.sm_write(index, register, value, cx.cycle)?;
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
        self.state = State::new(self.state.name, self.state.version, self.state.cycle);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle))
    }
}
