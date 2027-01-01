//! The DMA controller, as on the STM32C0: RM0490 rev 6 chapter 11. A bus
//! master with channels, three on the STM32C0, each of which moves a block of
//! data, one item at a time, between two addresses.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function serves the channels in turn.
//! Each item is a single transfer: the arbiter picks the active channel with
//! the highest priority, PL and then the lowest number, but after an item of
//! a memory-to-memory transfer another channel if one is active (section
//! 11.4.4). The DMA reads the item from its source and writes it to its
//! destination, then decrements DMA_CNDTRx (section 11.4.3). DIR picks which
//! of DMA_CPARx and DMA_CMARx is the source. A source narrower than the
//! destination is zero-extended, and a wider one gives its low bits (table
//! 45). An address is aligned to its size, and moves on by it after each item
//! if PINC or MINC says so. DMA_CPARx and DMA_CMARx keep their values
//! (section 11.4.5).
//!
//! The half-transfer, transfer-complete and transfer-error flags in DMA_ISR
//! request the channel's interrupt where DMA_CCRx enables them. On the STM32C0
//! channel 1 has an interrupt of its own, and channels 2 and 3 share one. A
//! read or write that nothing answers is a transfer error, which disables the
//! channel (section 11.4.7). After the last item a channel stays enabled and
//! serves nothing more, as DMA_CNDTRx is 0. In circular mode DMA_CNDTRx and the
//! addresses start again.
//!
//! The timing is that of AN2548 rev 9 section 5.1: two cycles of arbitration,
//! two to read and one to write, so a channel alone moves an item every five
//! cycles. When more than one channel requests, the next arbitration is made
//! while the bus is in use (section 5.2), and an item takes three.
// TODO: measure on hardware: the cycles of a read from SRAM and from flash,
// for which AN2548 rev 9 section 5.1 gives an AHB peripheral's two and
// nothing for flash wait states; at which item HTIF rises when the number of
// items is odd (the model: once half or more are done, so after the third of
// five).
//!
//! A channel without MEM2MEM serves the request line that its DMAMUX
//! channel picks when it is enabled, an item for each request. The USARTs,
//! SPI1 and I2C1 raise their requests (RM0490 rev 6 sections 26.5.19, 27.5.9
//! and 25.7), and so do the update and capture/compare events of TIM1, TIM3,
//! TIM16 and TIM17 (sections 17.4.4, 18.4.4 and 20.6.3). The other
//! peripherals refuse their DMA enables, so a channel that waits on them
//! waits for ever.
//! The DMA acknowledges a request when it picks its item, by toggling a
//! signal of the line's own such as `TIM3_UP_DMA_ACK`. A timer's request is
//! an event, and it holds it until then. Another signal, such as
//! `TIM3_UP_DMA_READY`, is high while an enabled channel with items left
//! serves the line, so that a timer can tell a lost request from one that
//! nothing waits for.
//! After an item the request is acknowledged, and the channel serves it
//! again from the second cycle after the write (AN2548 rev 9 section 5.2).
//! A peripheral's registers are on the APB. An access to them is the one the
//! CPU would make, with the item's size, and the bridge makes a narrow one a
//! word where the peripheral takes words (section 11.4.6 and [`crate::apb`]).
//! It takes two PCLK cycles and one more HCLK cycle if PCLK is slower
//! (AN2548 rev 9 section 5.1.2), and the extra PCLK cycles that PWR's
//! registers take (see `crate::pwr::extra_apb_cycles`).
// TODO: measure on hardware: whether a write to the APB takes as long as a
// read, as the model has it, and the cycle at which a peripheral's request
// reaches the arbiter.
//!
//! RCC may stop the DMA's clock. With items left in an enabled channel the DMA
//! stands still until the clock is back, which is a finding, and then goes on
//! where it was. A request that comes meanwhile waits for it.
//!
//! Not modelled, and a fault: a transfer to or from the registers of a
//! peripheral off the APB, a channel disabled while it transfers, or enabled
//! again without a new DMA_CNDTRx after it was stopped (section 11.4.5 rules
//! out that resumption), and two enabled channels on one request line. So is
//! a change of DMA_CCRx other than its interrupt enables and EN while EN is
//! set, of DMA_CNDTRx, DMA_CPARx or DMA_CMARx while it is set, MEM2MEM with
//! CIRC, the reserved sizes, byte and halfword accesses, which section 11.6
//! rules out, and accesses with the clock disabled in RCC. The CPU and the
//! DMA do not wait for each other on the bus, as they would when both use the
//! same memory (AN2548 rev 9 section 5.3).
//!
//! Another family's DMA with these registers can use the model through
//! [`add_with`], with what differs in [`Traits`]. The PY32F032's channels
//! transfer in blocks, which `blocks` has.
//!
//! # The STM32F3
//!
//! RM0316 rev 10 chapter 13 gives the F303xB/C/D/E's DMA1 7 channels and DMA2
//! 5 (table 75), each with an interrupt of its own, and the C0's registers and
//! behaviour. There is no DMAMUX: the requests of each channel's row in tables
//! 76 and 78 are ORed into it (section 13.3.2), and [`f3_add`] serves those
//! of the SPIs, the U(S)ARTs, the I2Cs and the timers. Two of them at once on a
//! channel are a fault, as "only one request must be enabled at a time". SYSCFG
//! refuses the remaps that move some to other channels. With no DMAMUX, the
//! DMAs tell the peripherals what the channels that serve them have done by
//! request signal, in [`dmamux::Routes::fixed`]. A transfer to or from GPIO,
//! which is on the AHB, is a fault as one to any peripheral off the APB.
//!
//! The STM32F4's DMA has streams instead, and the STM32U5's have FIFOs and
//! linked lists. They have models of their own, [`f4`] and [`u5`].
// TODO: route the requests of the other peripherals of tables 76 and 78 when
// they are modelled.

use std::ops::Range;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, BusError, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets};

use self::blocks::Blocks;
use crate::clocks::{Apb, apb_of};
use crate::dmamux::{Progress, Serving, progress_tell};
use crate::gate::{self, Gate, Hold};
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, dmamux, pwr,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const ISR: u32 = 0x00;
    pub const IFCR: u32 = 0x04;
    /// DMA_CCRx is at `CCR + STRIDE * (x - 1)`, and the other registers of
    /// channel x after it.
    pub const CCR: u32 = 0x08;
    pub const CNDTR: u32 = 0x0C;
    pub const CPAR: u32 = 0x10;
    pub const CMAR: u32 = 0x14;
    pub const STRIDE: u32 = 0x14;
}

// DMA_CCRx, section 11.6.3.
pub const EN: u32 = 1 << 0;
pub const TCIE: u32 = 1 << 1;
pub const HTIE: u32 = 1 << 2;
pub const TEIE: u32 = 1 << 3;
pub const DIR: u32 = 1 << 4;
pub const CIRC: u32 = 1 << 5;
pub const PINC: u32 = 1 << 6;
pub const MINC: u32 = 1 << 7;
pub const PSIZE: u32 = 0b11 << 8;
pub const MSIZE: u32 = 0b11 << 10;
pub const PL: u32 = 0b11 << 12;
pub const MEM2MEM: u32 = 1 << 14;
/// What may change while EN is set: the interrupt enables, which are "not
/// read-only when the channel is enabled", and EN.
const WHILE_ENABLED: u32 = EN | TCIE | HTIE | TEIE;

// DMA_ISR and DMA_IFCR, sections 11.6.1 and 11.6.2: channel x's flags are
// these, shifted by 4 * (x - 1).
pub const GIF: u32 = 1 << 0;
pub const TCIF: u32 = 1 << 1;
pub const HTIF: u32 = 1 << 2;
pub const TEIF: u32 = 1 << 3;

/// AN2548 rev 9 section 5.1.1: tA, the arbitration with the address
/// computation, takes a "minimum of two AHB clock cycles".
const ARBITRATION: u64 = 2;
/// AN2548 rev 9 section 5.1.1: tRD, a read, takes a "minimum of two AHB clock
/// cycles for an AHB peripheral". The model reads memory in as many.
const READ: u64 = 2;
/// AN2548 rev 9 section 5.1.1: tWR, a write to SRAM, takes "1 AHB clock cycle".
const WRITE: u64 = 1;
/// AN2548 rev 9 section 5.2: tAck, after which the same channel may serve
/// its peripheral's next request, is "1 AHB clock cycle".
const ACKNOWLEDGE: u64 = 1;

/// The registers of the DMA of a C011 or C031, with the reset values of
/// section 11.6.
pub const REGISTERS: &[ModelledRegister] = SEVEN_CHANNELS.split_at(2 + 4 * 3).0;

/// The registers of a DMA with seven channels.
pub const SEVEN_CHANNELS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "IFCR", offset: reg::IFCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "CNDTR1", offset: reg::CNDTR, reset: Some(0) },
    ModelledRegister { name: "CPAR1", offset: reg::CPAR, reset: Some(0) },
    ModelledRegister { name: "CMAR1", offset: reg::CMAR, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR2", offset: reg::CNDTR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR2", offset: reg::CPAR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR2", offset: reg::CMAR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR3", offset: reg::CNDTR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR3", offset: reg::CPAR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR3", offset: reg::CMAR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR4", offset: reg::CNDTR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR4", offset: reg::CPAR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR4", offset: reg::CMAR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR5", offset: reg::CCR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR5", offset: reg::CNDTR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR5", offset: reg::CPAR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR5", offset: reg::CMAR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR6", offset: reg::CCR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR6", offset: reg::CNDTR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR6", offset: reg::CPAR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR6", offset: reg::CMAR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR7", offset: reg::CCR + 6 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR7", offset: reg::CNDTR + 6 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR7", offset: reg::CPAR + 6 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR7", offset: reg::CMAR + 6 * reg::STRIDE, reset: Some(0) },
];

/// The registers of a DMA with three channels that have blocks: PY32F032
/// Reference Manual (Chinese) V0.3 section 11.4.
pub const BLOCK_REGISTERS: &[ModelledRegister] = SEVEN_BLOCK_CHANNELS.split_at(2 + 5 * 3).0;

/// The registers of a DMA with seven channels that have blocks: PY32L090
/// Reference Manual (Chinese) V0.2 section 9.5.
pub const SEVEN_BLOCK_CHANNELS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "IFCR", offset: reg::IFCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "CNDTR1", offset: reg::CNDTR, reset: Some(0) },
    ModelledRegister { name: "CPAR1", offset: reg::CPAR, reset: Some(0) },
    ModelledRegister { name: "CMAR1", offset: reg::CMAR, reset: Some(0) },
    ModelledRegister { name: "CCCFGR1", offset: blocks::CCCFGR, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR2", offset: reg::CNDTR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR2", offset: reg::CPAR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR2", offset: reg::CMAR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCCFGR2", offset: blocks::CCCFGR + reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR3", offset: reg::CNDTR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR3", offset: reg::CPAR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR3", offset: reg::CMAR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCCFGR3", offset: blocks::CCCFGR + 2 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR4", offset: reg::CNDTR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR4", offset: reg::CPAR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR4", offset: reg::CMAR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCCFGR4", offset: blocks::CCCFGR + 3 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR5", offset: reg::CCR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR5", offset: reg::CNDTR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR5", offset: reg::CPAR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR5", offset: reg::CMAR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCCFGR5", offset: blocks::CCCFGR + 4 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR6", offset: reg::CCR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR6", offset: reg::CNDTR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR6", offset: reg::CPAR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR6", offset: reg::CMAR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCCFGR6", offset: blocks::CCCFGR + 5 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCR7", offset: reg::CCR + 6 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CNDTR7", offset: reg::CNDTR + 6 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CPAR7", offset: reg::CPAR + 6 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CMAR7", offset: reg::CMAR + 6 * reg::STRIDE, reset: Some(0) },
    ModelledRegister { name: "CCCFGR7", offset: blocks::CCCFGR + 6 * reg::STRIDE, reset: Some(0) },
];

/// The registers of channels 4 to 7, which a DMA of the STM32F3 has where its
/// description gives them, with the reset values of RM0316 rev 10 section
/// 13.6.
pub const F3_CHANNELS: &[ModelledRegister] = SEVEN_CHANNELS.split_at(2 + 4 * 3).1;

/// The requests of the SPIs, the U(S)ARTs, the I2Cs and the timers that each
/// channel of the STM32F303xB/C/D/E's DMA1 ORs, from channel 1, as SYSCFG_CFGR1
/// is after reset (RM0316 rev 10 table 76). A timer's trigger and commutation
/// requests are one, TRGI_COM, or TRGI without commutation.
const F3_DMA1_REQUESTS: [&[(&str, &str)]; 7] = [
    &[("I2C3", "TX"), ("TIM2", "CH3"), ("TIM4", "CH1"), ("TIM17", "CH1"), ("TIM17", "UP")],
    &[
        ("SPI1", "RX"),
        ("USART3", "TX"),
        ("I2C3", "RX"),
        ("TIM1", "CH1"),
        ("TIM2", "UP"),
        ("TIM3", "CH3"),
    ],
    &[
        ("SPI1", "TX"),
        ("USART3", "RX"),
        ("TIM1", "CH2"),
        ("TIM3", "CH4"),
        ("TIM3", "UP"),
        ("TIM16", "CH1"),
        ("TIM16", "UP"),
    ],
    &[
        ("SPI2", "RX"),
        ("USART1", "TX"),
        ("I2C2", "TX"),
        ("TIM1", "CH4"),
        ("TIM1", "TRGI_COM"),
        ("TIM4", "CH2"),
    ],
    &[
        ("SPI2", "TX"),
        ("USART1", "RX"),
        ("I2C2", "RX"),
        ("TIM1", "UP"),
        ("TIM2", "CH1"),
        ("TIM4", "CH3"),
        ("TIM15", "CH1"),
        ("TIM15", "UP"),
        ("TIM15", "TRGI_COM"),
    ],
    &[("USART2", "RX"), ("I2C1", "TX"), ("TIM1", "CH3"), ("TIM3", "CH1"), ("TIM3", "TRGI")],
    &[("USART2", "TX"), ("I2C1", "RX"), ("TIM2", "CH2"), ("TIM2", "CH4"), ("TIM4", "UP")],
];

/// Those of its DMA2 (table 78).
const F3_DMA2_REQUESTS: [&[(&str, &str)]; 5] = [
    &[("SPI3", "RX"), ("TIM8", "CH3"), ("TIM8", "UP"), ("TIM20", "CH1")],
    &[("SPI3", "TX"), ("TIM8", "CH4"), ("TIM8", "TRGI_COM"), ("TIM20", "CH2")],
    &[("UART4", "RX"), ("TIM6", "UP"), ("TIM8", "CH1"), ("TIM20", "CH3"), ("TIM20", "UP")],
    &[("SPI4", "RX"), ("TIM7", "UP"), ("TIM20", "CH4"), ("TIM20", "TRGI_COM")],
    &[("SPI4", "TX"), ("UART4", "TX"), ("TIM8", "CH2")],
];

/// What differs between the DMAs that share this model.
#[derive(Clone, Copy, Debug)]
pub struct Traits {
    /// Whether the channels have blocks, as the PY32F032's: see
    /// `blocks`.
    pub blocks: bool,
    /// After how many items of a block HTIF rises, for the items of the block.
    /// It does not rise for 0.
    pub half: fn(u32) -> u32,
    /// Whether another channel that requests is served after an item of a
    /// memory-to-memory transfer, whatever its priority.
    pub alternates: bool,
    /// Whether TEIF keeps a channel from being enabled again.
    pub error_locks: bool,
    /// Whether a write to DMA_CCRx that clears EN may change its other bits
    /// too.
    pub rewrites_disabled: bool,
    /// Whether DMA_IFCR takes a write of ones to all of its bits, which clears
    /// every flag, though some are reserved.
    pub clears_all: bool,
    /// The APB clock cycles that an access to PWR takes beyond a standard one,
    /// for the register's offset and whether it is a write.
    pub extra_pwr_cycles: fn(u32, bool) -> u64,
}

impl Traits {
    /// Those of the STM32C0.
    pub const STM32C0: Traits = Traits {
        blocks: false,
        // The model's choice for an odd number: see the module's documentation.
        half: |items| items.div_ceil(2),
        // Section 11.4.4.
        alternates: true,
        // Section 11.4.7.
        error_locks: true,
        // TODO: section 11.6.3 has some of the bits read-only while EN is set,
        // and says of the others that they are not.
        rewrites_disabled: false,
        clears_all: false,
        extra_pwr_cycles: pwr::extra_apb_cycles,
    };

    /// Those of the STM32F3.
    pub const STM32F3: Traits = Traits {
        blocks: false,
        // Measured on a revision Y STM32F303RET6 on a NUCLEO-F303RE: a
        // memory-to-memory block of one item leaves DMA_ISR at 0x7. An odd
        // number of more is the model's choice, as on the STM32C0.
        half: |items| items.div_ceil(2),
        // RM0316 rev 10 section 13.4.3, as RM0490 rev 6 section 11.4.4.
        alternates: true,
        // Section 13.4.6.
        error_locks: true,
        rewrites_disabled: false,
        clears_all: false,
        // TODO: measure on hardware: the cycles of the DMA's accesses to PWR.
        extra_pwr_cycles: |_, _| 0,
    };
}

/// Add the DMA, with the request lines of the DMAMUX.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(description, chip, cx, dmamux::request_lines(chip), Traits::STM32C0);
}

/// Add DMA1 or DMA2 of the STM32F303xB/C/D/E, whose channels each serve fixed
/// requests, without a DMAMUX.
pub fn f3_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let requests = match description.name.as_str() {
        "DMA1" => F3_DMA1_REQUESTS.as_slice(),
        "DMA2" => F3_DMA2_REQUESTS.as_slice(),
        name => panic!("the STM32F3 has no {name}"),
    };
    add_fixed(description, chip, cx, requests, Traits::STM32F3);
}

/// Add a DMA whose channels each serve fixed requests, without a DMAMUX.
///
/// `requests` has the peripheral and the name of each request that a channel
/// ORs, from channel 1. Those of a peripheral that the chip does not have are
/// left out.
///
/// # Panics
///
/// If the interrupts are not those of all channels, in order.
pub fn add_fixed(
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
    requests: &[&[(&str, &str)]],
    traits: Traits,
) {
    let has = |peripheral| chip.peripheral(peripheral).is_some();
    let lines = (0..).zip(requests).flat_map(|(x, &row)| {
        let row = row.iter().filter(move |&&(peripheral, _)| has(peripheral));
        row.map(move |&(peripheral, request)| (x, dmamux::request_of(peripheral, request)))
    });
    let lines: Vec<_> = lines.collect();
    add_routed(description, chip, cx, lines.into_iter(), traits, true);
}

/// Add a DMA that serves `lines`: the number of each, which
/// [`dmamux::Routes`] picks for a channel, and its request's signal.
///
/// The description gives it its channels, by their DMA_CCRx, and its
/// interrupts. The name of an interrupt ends in the numbers of its channels, as
/// in `Channel2_3`.
///
/// # Panics
///
/// If the interrupts are not those of all channels, in order.
pub fn add_with(
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
    lines: impl Iterator<Item = (u32, String)>,
    traits: Traits,
) {
    add_routed(description, chip, cx, lines, traits, false);
}

/// Add a DMA, whose channel x serves the lines numbered x - 1 if `fixed`, and
/// otherwise the line that [`dmamux::Routes`] gives it.
fn add_routed(
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
    lines: impl Iterator<Item = (u32, String)>,
    traits: Traits,
    fixed: bool,
) {
    let lines = lines.map(|(id, signal)| Line::new(id, signal, cx)).collect();
    let gate = cx.gate(&description.name);
    let mut regs = Regs::new(description, chip, gate, lines, traits);
    regs.fixed = fixed;
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// The interrupts of a DMA, each with its channels, 0 for channel 1.
fn interrupts_of(description: &PeripheralDescription) -> Vec<(u32, Range<usize>)> {
    let mut next = 0;
    let named = description.interrupts.iter().zip(&description.interrupt_names);
    let interrupts = named.map(|(&irq, name)| {
        let first = next;
        let numbers = name.rsplit(|c: char| c.is_ascii_alphabetic()).next().unwrap_or_default();
        for number in numbers.split('_') {
            next += 1;
            assert_eq!(number, next.to_string(), "the channels of a DMA's interrupt {name}");
        }
        (irq, first..next)
    });
    let interrupts = interrupts.collect();
    let has = |offset| description.registers.iter().any(|r| r.address == description.base + offset);
    let channels = (0..).take_while(|x| has(reg::CCR + reg::STRIDE * x));
    assert_eq!(channels.count(), next, "the interrupts of a DMA are those of its channels");
    interrupts
}

/// Serve the channels, one item at a time, and wait while none requests.
async fn behaviour(cx: Cx<Regs>) {
    // The cycle at which a masked arbitration's read comes: see the module's
    // documentation.
    let mut masked: Option<u64> = None;
    loop {
        let now = cx.now();
        let picked = cx.nets(|nets, _| cx.regs(|regs| regs.arbitrate(now, nets)));
        let (x, read_at) = match (picked, masked.take()) {
            (Some(x), Some(read_at)) => (x, read_at),
            (Some(x), None) => (x, now + ARBITRATION),
            (None, _) => {
                let (nets, ready) = cx.regs(|regs| regs.waits(now));
                let mut waits: Vec<_> = nets.into_iter().map(|net| cx.changed(net)).collect();
                waits.push(cx.written());
                waits.extend(ready.map(|cycle| cx.until(cycle)));
                first(waits).await;
                continue;
            }
        };
        let read = cx.access(|regs, bus| {
            if let Err(what) = regs.acknowledge(x, bus) {
                bus.fault(PeripheralFault::Unmodelled { what });
                return None;
            }
            regs.serving = Some(x);
            let serving = regs.item_under_way(x);
            regs.under_way = Some(serving);
            regs.progress_publish(bus);
            if let Some(routes) = regs.routes(bus) {
                routes.serving = Some(serving);
            }
            Some(regs.channels[x].source())
        });
        let Some(read) = read else { return };
        cx.until(read_at).await;
        let Some((value, read_cycles)) = item(&cx, read, None).await else { return };
        let Ok(value) = value else {
            cx.access(|regs, bus| regs.fail(x, bus));
            cx.until(read_at + 1).await;
            continue;
        };
        let write_at = read_at + read_cycles;
        cx.until(write_at).await;
        let write = cx.regs(|regs| regs.channels[x].destination());
        let Some((written, write_cycles)) = item(&cx, write, Some(value)).await else { return };
        if written.is_err() {
            cx.access(|regs, bus| regs.fail(x, bus));
            cx.until(write_at + 1).await;
            continue;
        }
        let done = write_at + write_cycles - 1;
        cx.access(|regs, bus| {
            regs.transferred(x, bus.cycle, done);
            regs.under_way = None;
            regs.drive_ready(bus);
            regs.publish_enabled(bus);
            if let Some(routes) = regs.routes(bus) {
                routes.serving = None;
            }
        });
        cx.until(done).await;
        // AN2548 rev 9 section 5.2: "When more than one channel is
        // requesting a DMA transfer, the DMA request arbitration can be
        // performed meanwhile the two last cycles of when the AHB bus is
        // accessed by the DMA."
        let requesting = cx.nets(|nets, _| cx.regs(|regs| regs.finished(done, nets)));
        if requesting > 1 {
            masked = Some(done + 1);
        } else {
            cx.until(done + 1).await;
        }
    }
}

/// Read an item, or write `value`, at the cycle being processed, as the
/// bus that `addr` is on takes it. Returns what the bus answered
/// and the cycles the access takes, or None after stopping the run for an
/// address the model does not reach.
async fn item(
    cx: &Cx<Regs>,
    (addr, size): (u32, Size),
    value: Option<u32>,
) -> Option<(Result<u32, BusError>, u64)> {
    let bus = cx.access(|regs, bus| {
        let found = regs.bus(addr, value.is_some());
        if let Err(what) = found {
            bus.fault(PeripheralFault::Unmodelled { what });
        }
        found.ok().map(|on| {
            let clocks = &bus.shared::<Shared>().clocks;
            let divider = if let Bus::Apb(_, apb) = on { clocks.divider(apb) } else { 1 };
            (on, divider)
        })
    });
    let (on, divider) = bus?;
    // The access is the one the CPU would make. The bridge makes a narrow one
    // to the APB a word where the peripheral takes words (see `crate::apb`).
    let answer = match value {
        None => cx.bus_read(addr, size).await,
        Some(value) => cx.bus_write(addr, size, value).await.map(|()| value),
    };
    let cycles = match (on, value) {
        (Bus::Memory, None) => READ,
        (Bus::Memory, Some(_)) => WRITE,
        // AN2548 rev 9 section 5.1.2: "two APB clock cycles as the base
        // minimum, one extra AHB cycle for bridge synchronization if the APB
        // frequency is lower than AHB".
        (Bus::Apb(extra, _), _) => (2 + extra) * divider + u64::from(divider > 1),
    };
    Some((answer, cycles))
}

/// Where an address is, as the DMA reaches it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Bus {
    /// Memory, or nothing.
    Memory,
    /// A peripheral on an APB, with the APB clock cycles the access takes
    /// beyond a standard one.
    Apb(u64, Apb),
}

/// A peripheral's registers as the DMA reaches them.
#[derive(Clone, Copy, Debug)]
struct Target {
    first: u32,
    last: u32,
    /// The APB the peripheral is on, if it is.
    apb: Option<Apb>,
    /// The APB clock cycles an access to a register takes beyond a standard
    /// one, for its offset and whether it is a write.
    extra: fn(u32, bool) -> u64,
}

impl Target {
    /// The peripherals of `chip`, those of PWR with `extra` cycles.
    fn all(chip: &Description, extra: fn(u32, bool) -> u64) -> Vec<Target> {
        let targets = chip.peripherals.iter().map(|p| Target {
            first: p.base,
            last: p.base + (p.size - 1),
            apb: apb_of(chip, &p.name),
            extra: if p.kind == "pwr" { extra } else { |_, _| 0 },
        });
        targets.collect()
    }

    /// The one of `targets` at `addr`, if one is.
    fn at(targets: &[Target], addr: u32) -> Option<&Target> {
        targets.iter().find(|target| (target.first..=target.last).contains(&addr))
    }
}

/// One channel's registers, and where its transfer is.
#[derive(Clone, Debug, Default)]
struct Channel {
    ccr: u32,
    /// DMA_CNDTRx's NDT: the items left.
    ndt: u32,
    /// The number of items written to DMA_CNDTRx, which circular mode
    /// starts again with.
    programmed: u32,
    cpar: u32,
    cmar: u32,
    /// The current peripheral and memory addresses (section 11.4.3).
    pa: u32,
    ma: u32,
    /// TCIF, HTIF and TEIF, as in DMA_ISR for channel 1.
    flags: u32,
    /// The cycle at which each of TCIF, HTIF and TEIF last rose, by bit.
    raised_at: [u64; 4],
    /// Disabled while it had items left: it may not resume.
    stopped: bool,
    /// The request lines it serves, latched when it is enabled, as indices
    /// into [`Regs::lines`]: none in memory-to-memory mode, nor for a line no
    /// peripheral drives, and more than one where a chip ORs them.
    lines: Vec<usize>,
    /// The cycle from which it may serve its next request.
    ready_from: u64,
    /// The items of the block under way, which is [`Channel::programmed`] but
    /// for the last of a DMA with blocks.
    block: u32,
    /// What a DMA with blocks has besides.
    blocks: Option<Blocks>,
}

impl Channel {
    fn enabled(&self) -> bool {
        self.ccr & EN != 0
    }

    fn memory_to_memory(&self) -> bool {
        self.ccr & MEM2MEM != 0
    }

    /// Whether the arbiter would serve it at `cycle`: an enabled channel with
    /// items left that starts on its own, or whose peripheral requests.
    fn requesting(&self, cycle: u64, nets: &Nets, lines: &[Line]) -> bool {
        let requested = |line: usize| {
            nets.level(lines[line].request) == Level::High && cycle >= self.ready_from
        };
        self.enabled()
            && self.ndt != 0
            && !self.is_suspended()
            && (self.memory_to_memory()
                || self.is_in_bulk()
                || self.lines.iter().any(|&line| requested(line)))
    }

    /// A block is over, and waits for its flag to be cleared.
    fn is_suspended(&self) -> bool {
        self.flags & TCIF != 0 && self.blocks.is_some_and(|blocks| blocks.suspends())
    }

    /// One request has started a block that is not over.
    fn is_in_bulk(&self) -> bool {
        (1..self.block).contains(&self.ndt) && self.blocks.is_some_and(|blocks| blocks.is_bulk())
    }

    /// Keep the bus from the other channels after an item.
    fn holds_the_bus(&self) -> bool {
        self.enabled()
            && self.ndt != 0
            && (self.is_in_bulk() || self.blocks.is_some_and(|blocks| blocks.holds_the_bus()))
    }

    fn priority(&self) -> u32 {
        self.blocks.map_or((self.ccr & PL) >> 12, |blocks| blocks.priority())
    }

    /// The size of an item at the peripheral's and at the memory's address.
    fn sizes(&self) -> (Size, Size) {
        let size = |bits: u32| match bits {
            0 => Size::Byte,
            1 => Size::Half,
            _ => Size::Word,
        };
        (size((self.ccr & PSIZE) >> 8), size((self.ccr & MSIZE) >> 10))
    }

    /// Where the next item is read, and its size.
    fn source(&self) -> (u32, Size) {
        let (psize, msize) = self.sizes();
        if self.ccr & DIR != 0 {
            (aligned(self.ma, msize), msize)
        } else {
            (aligned(self.pa, psize), psize)
        }
    }

    /// Where the next item is written, and its size.
    fn destination(&self) -> (u32, Size) {
        let (psize, msize) = self.sizes();
        if self.ccr & DIR != 0 {
            (aligned(self.pa, psize), psize)
        } else {
            (aligned(self.ma, msize), msize)
        }
    }

    /// Start from DMA_CPARx and DMA_CMARx.
    fn restart(&mut self) {
        self.pa = self.cpar;
        self.ma = self.cmar;
    }

    /// A block is over at `cycle`, on a DMA with blocks: go on with the next,
    /// or stop.
    fn block_end(&mut self, cycle: u64) {
        let Some(blocks) = &mut self.blocks else { return };
        let (reloads_pa, reloads_ma) = blocks.reloads();
        match blocks.next(self.programmed) {
            Some(items) => {
                (self.ndt, self.block) = (items, items);
                self.pa = if reloads_pa { self.cpar } else { self.pa };
                self.ma = if reloads_ma { self.cmar } else { self.ma };
            }
            None => {
                self.ccr &= !EN;
                // In circular mode, DMA_CNDTRx has its value again.
                self.ndt = if self.ccr & CIRC != 0 { self.programmed } else { 0 };
                self.raise(GIF, cycle);
            }
        }
    }

    fn raise(&mut self, flag: u32, cycle: u64) {
        self.flags |= flag;
        self.raised_at[flag.trailing_zeros() as usize] = cycle;
    }

    /// Whether an enabled flag has requested the interrupt by `cycle`: from
    /// the cycle after it rose.
    fn interrupt(&self, cycle: u64) -> bool {
        let raised = |flag: u32| {
            self.flags & flag != 0 && self.raised_at[flag.trailing_zeros() as usize] < cycle
        };
        let enabled = [(TCIF, TCIE), (HTIF, HTIE), (TEIF, TEIE)]
            .into_iter()
            .any(|(flag, enable)| self.ccr & enable != 0 && raised(flag));
        // Without blocks, GIF is none of the channel's flags.
        enabled || raised(GIF) && self.blocks.is_some_and(|blocks| blocks.interrupts_at_the_end())
    }
}

/// `addr` with the bits below `size` cleared. Sections 11.6.5 and 11.6.6:
/// for 16 bits "bit 0 … is ignored", and for 32 bits "bits 1 and 0".
fn aligned(addr: u32, size: Size) -> u32 {
    addr & !(size.bytes() - 1)
}

/// The registers and the channels.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    traits: Traits,
    /// The interrupts, each with its channels.
    irqs: Vec<(u32, Range<usize>)>,
    channels: Vec<Channel>,
    /// Whether channel x serves the lines numbered x - 1, without a DMAMUX.
    /// The DMA then keeps what it does from [`dmamux::Routes`], which serves
    /// one DMA only.
    fixed: bool,
    /// The channel whose item was the last, if it is a memory-to-memory
    /// transfer.
    after_memory: Option<usize>,
    /// The channel that keeps the bus, on a DMA with blocks.
    holding: Option<usize>,
    /// The channel whose item is under way, from its arbitration to its
    /// last cycle.
    serving: Option<usize>,
    /// That item, for the peripherals.
    under_way: Option<Serving>,
    /// The chip's peripherals as the DMA reaches them.
    peripherals: Vec<Target>,
    /// The request lines that the chip's peripherals drive.
    lines: Vec<Line>,
}

/// A request line, as the DMA sees it.
#[derive(Clone, Debug)]
struct Line {
    /// Its DMAREQ_ID (RM0490 rev 6 table 49), or where the requests are fixed,
    /// the channel that serves it, from 0.
    id: u32,
    /// The name of its request's signal.
    signal: String,
    request: NetId,
    /// The driver of its acknowledge, and the level it last drove. Each
    /// acknowledge changes the level, so that a peripheral sees each one in
    /// the signal's history.
    acknowledge: DriverId,
    level: bool,
    /// The driver of the signal that is high while an enabled channel with
    /// items left serves the line, and so waits for its requests, and what
    /// it last drove: None before the first time.
    ready: DriverId,
    waiting: Option<bool>,
}

impl Line {
    /// The line `id`, with its request on `signal`.
    fn new(id: u32, signal: String, cx: &mut Context) -> Self {
        let acknowledge = cx.signal(&dmamux::acknowledge_of(&signal));
        let acknowledge = cx.sim.driver_add(acknowledge, INTERNAL);
        let ready = cx.signal(&dmamux::ready_of(&signal));
        let ready = cx.sim.driver_add(ready, INTERNAL);
        let request = cx.signal(&signal);
        Line { id, signal, request, acknowledge, level: false, ready, waiting: None }
    }

    /// Acknowledge the request.
    fn acknowledge(&mut self, cx: &mut BusCx) {
        self.level = !self.level;
        cx.drive(self.acknowledge, if self.level { Drive::High } else { Drive::Low });
    }

    /// Drive the ready signal, if it changed.
    fn drive_ready(&mut self, waiting: bool, cx: &mut BusCx) {
        if self.waiting != Some(waiting) {
            self.waiting = Some(waiting);
            cx.drive(self.ready, if waiting { Drive::High } else { Drive::Low });
        }
    }

    /// Go on with the acknowledge at `level`, where it was before the DMA was
    /// reset, as every change of it is one.
    fn keep(&mut self, level: bool, cx: &mut BusCx) {
        self.level = level;
        cx.drive(self.acknowledge, if level { Drive::High } else { Drive::Low });
    }
}

impl Regs {
    fn new(
        description: &PeripheralDescription,
        chip: &Description,
        gate: Gate,
        lines: Vec<Line>,
        traits: Traits,
    ) -> Self {
        let irqs = interrupts_of(description);
        let channels = irqs.last().map_or(0, |(_, channels)| channels.end);
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            traits,
            irqs,
            channels: vec![
                Channel {
                    blocks: traits.blocks.then(|| Blocks::new(channels as u32)),
                    ..Channel::default()
                };
                channels
            ],
            fixed: false,
            after_memory: None,
            holding: None,
            serving: None,
            under_way: None,
            peripherals: Target::all(chip, traits.extra_pwr_cycles),
            lines,
        }
    }

    /// The channel to serve next: the requesting one with the highest PL,
    /// and of those the lowest number. After an item of a memory-to-memory
    /// transfer, another channel if one requests (section 11.4.4).
    fn arbitrate(&self, cycle: u64, nets: &Nets) -> Option<usize> {
        if self.holding.is_some() {
            return self.holding;
        }
        let best = |passed: Option<usize>| {
            let channels = self.channels.iter().enumerate();
            let requesting = channels
                .filter(|&(x, c)| c.requesting(cycle, nets, &self.lines) && Some(x) != passed);
            // `max_by_key` takes the last of equals, so the numbers count
            // down.
            requesting.rev().max_by_key(|(_, channel)| channel.priority()).map(|(x, _)| x)
        };
        // Section 11.4.4: "Whenever there is another concurrent active
        // requested channel, the DMA arbiter automatically alternates and
        // grants the other highest-priority requested channel, which may be
        // of lower priority than the memory-to-memory channel."
        self.after_memory.and_then(|x| best(Some(x))).or_else(|| best(None))
    }

    /// The bus that `addr` is on. A peripheral elsewhere is refused.
    fn bus(&self, addr: u32, write: bool) -> Result<Bus, &'static str> {
        match Target::at(&self.peripherals, addr) {
            None => Ok(Bus::Memory),
            Some(&Target { apb: Some(apb), first, extra, .. }) => {
                Ok(Bus::Apb(extra(addr - first, write), apb))
            }
            Some(_) => Err("a DMA transfer to or from the registers of a peripheral off the APB"),
        }
    }

    /// What to wait for while no channel requests at `cycle`: the request
    /// lines of the enabled channels, and the cycle from which one may serve
    /// its next request.
    fn waits(&self, cycle: u64) -> (Vec<NetId>, Option<u64>) {
        let enabled = self.channels.iter().filter(|channel| channel.enabled());
        let lines = enabled.clone().flat_map(|channel| &channel.lines);
        let nets = lines.map(|&line| self.lines[line].request);
        let nets = nets.collect();
        let ready = enabled.map(|channel| channel.ready_from).filter(|&from| from > cycle).min();
        (nets, ready)
    }

    /// The item that channel `x` is moving, for the other peripherals.
    fn item_under_way(&self, x: usize) -> Serving {
        let channel = &self.channels[x];
        let last = channel.ndt == 1;
        let left = if let Some(mut blocks) = channel.blocks.filter(|_| last) {
            blocks.next(channel.programmed).unwrap_or(0)
        } else if last && channel.ccr & CIRC != 0 {
            channel.programmed
        } else {
            channel.ndt.saturating_sub(1)
        };
        Serving { channel: x, last, left }
    }

    /// The bus refused channel `x`'s item.
    fn fail(&mut self, x: usize, cx: &mut BusCx) {
        self.transfer_error(x, cx.cycle);
        self.under_way = None;
        self.progress_publish(cx);
        if let Some(routes) = self.routes(cx) {
            routes.serving = None;
        }
        self.tell_gate(cx);
    }

    /// Channel `x` has written its item at `cycle`, and is done with it at
    /// `done`: count it, raise the flags it earns, and start again in
    /// circular mode.
    fn transferred(&mut self, x: usize, cycle: u64, done: u64) {
        let channel = &mut self.channels[x];
        self.after_memory = (self.traits.alternates && channel.memory_to_memory()).then_some(x);
        channel.ready_from = done + 1 + ACKNOWLEDGE;
        let (psize, msize) = channel.sizes();
        let (pa_falls, ma_falls) = channel.blocks.map_or((false, false), |b| b.goes_down());
        let moved = |addr: u32, size: Size, falls: bool| {
            if falls { addr.wrapping_sub(size.bytes()) } else { addr.wrapping_add(size.bytes()) }
        };
        if channel.ccr & PINC != 0 {
            channel.pa = moved(channel.pa, psize, pa_falls);
        }
        if channel.ccr & MINC != 0 {
            channel.ma = moved(channel.ma, msize, ma_falls);
        }
        channel.ndt -= 1;
        if let Some(blocks) = &mut channel.blocks {
            blocks.count();
        }
        if channel.block - channel.ndt == (self.traits.half)(channel.block) {
            channel.raise(HTIF, cycle);
        }
        if channel.ndt == 0 && channel.blocks.is_some() {
            channel.raise(TCIF, cycle);
            channel.block_end(cycle);
        } else if channel.ndt == 0 {
            channel.raise(TCIF, cycle);
            // Section 11.4.5: "In circular mode, after the last data
            // transfer, the DMA_CNDTRx register is automatically reloaded".
            if channel.ccr & CIRC != 0 {
                channel.ndt = channel.programmed;
                channel.restart();
            }
        }
        self.holding = self.channels[x].holds_the_bus().then_some(x);
    }

    /// The item under way is done at `cycle`. Returns how many channels
    /// request then.
    fn finished(&mut self, cycle: u64, nets: &Nets) -> usize {
        self.serving = None;
        let requesting = |channel: &&Channel| channel.requesting(cycle, nets, &self.lines);
        self.channels.iter().filter(requesting).count()
    }

    /// Channel `x`'s read or write found nothing at `cycle`: the channel
    /// is disabled and TEIF rises (section 11.4.7).
    fn transfer_error(&mut self, x: usize, cycle: u64) {
        self.after_memory = None;
        self.holding = None;
        self.serving = None;
        let channel = &mut self.channels[x];
        channel.ccr &= !EN;
        channel.raise(TEIF, cycle);
    }

    // ---- registers ----

    fn isr(&self) -> u32 {
        let flags = self.channels.iter().map(|channel| {
            let global = if channel.flags != 0 && !self.traits.blocks { GIF } else { 0 };
            channel.flags | global
        });
        flags.enumerate().fold(0, |isr, (x, flags)| isr | flags << (4 * x))
    }

    /// The channel and the register at `offset`, as `reg`'s offsets for
    /// channel 1 give it.
    fn channel_register(&self, offset: u32) -> Option<(usize, u32)> {
        let from = offset.checked_sub(reg::CCR)?;
        let x = usize::try_from(from / reg::STRIDE).ok()?;
        let register = reg::CCR + from % reg::STRIDE;
        let last = if self.traits.blocks { blocks::CCCFGR } else { reg::CMAR };
        (x < self.channels.len() && register <= last).then_some((x, register))
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        if let Some((x, register)) = self.channel_register(offset) {
            let channel = &self.channels[x];
            return Ok(match (register, channel.blocks) {
                (reg::CCR, Some(blocks)) => blocks.ccr & !EN | channel.ccr & EN,
                (blocks::CCCFGR, Some(blocks)) => blocks.cccfgr(),
                (reg::CNDTR, Some(blocks)) if blocks.is_tail() => channel.programmed,
                (reg::CCR, _) => channel.ccr,
                (reg::CNDTR, _) => channel.ndt,
                (reg::CPAR, _) => channel.cpar,
                _ => channel.cmar,
            });
        }
        Ok(match offset {
            reg::ISR => self.isr(),
            // Write-only.
            reg::IFCR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn ifcr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let bits = (1 << (4 * self.channels.len())) - 1;
        let clears_all = self.traits.clears_all && value == u32::MAX;
        if value & !bits != 0 && !clears_all {
            return Err(PeripheralFault::Unmodelled {
                what: "a bit of DMA_IFCR that is reserved, or for a channel the chip does not have",
            });
        }
        for (x, channel) in self.channels.iter_mut().enumerate() {
            let clear = value >> (4 * x) & 0b1111;
            // Section 11.6.2: CGIFx clears every flag of the channel. GIFx is
            // the others' OR, so it clears with the last of them.
            channel.flags &= if clear & GIF != 0 && !self.traits.blocks { 0 } else { !clear };
        }
        Ok(())
    }

    fn ccr_write(&mut self, x: usize, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let channel = &self.channels[x];
        let old = channel.ccr;
        let mut blocks = channel.blocks;
        let (changed, value) = match &mut blocks {
            Some(blocks) => {
                let changed = (blocks.ccr ^ value) & !blocks::WHILE_ENABLED;
                (changed, blocks.ccr_take(value)?)
            }
            None if value & !0x7FFF != 0 => {
                return Err(PeripheralFault::Unmodelled { what: "a reserved bit of DMA_CCRx" });
            }
            None => ((old ^ value) & !WHILE_ENABLED, value),
        };
        let disables = value & EN == 0 && self.traits.rewrites_disabled;
        if old & EN != 0 && changed != 0 && !disables {
            // Section 11.6.3: the fields "must not be written when the channel
            // is enabled".
            return Err(PeripheralFault::Unmodelled {
                what: "a change of DMA_CCRx other than of TCIE, HTIE, TEIE or EN while EN is set",
            });
        }
        if value & PSIZE == PSIZE || value & MSIZE == MSIZE {
            return Err(PeripheralFault::Unmodelled { what: "a reserved size (11) in DMA_CCRx" });
        }
        let mut value = value;
        if channel.flags & TEIF != 0 && self.traits.error_locks {
            // Section 11.4.7: EN "cannot be set again by software … until the
            // TEIFx bit of the DMA_ISR register is cleared". A transfer error
            // cleared it.
            value &= !EN;
        }
        let enabling = old & EN == 0 && value & EN != 0;
        if enabling {
            let may_circle = blocks.is_some_and(|blocks| !blocks.holds_the_bus());
            if value & (MEM2MEM | CIRC) == MEM2MEM | CIRC && !may_circle {
                // Section 11.4.5: "The memory-to-memory mode must not be used
                // in circular mode."
                return Err(PeripheralFault::Unmodelled {
                    what: "a DMA channel enabled with both MEM2MEM and CIRC",
                });
            }
            if channel.stopped {
                return Err(PeripheralFault::Unmodelled {
                    // Section 11.4.5: "not supported by the DMA hardware".
                    what: "a DMA channel enabled again without a new DMA_CNDTRx after it was \
                           stopped",
                });
            }
        }
        let lines = if enabling && value & MEM2MEM == 0 { self.line(x, cx)? } else { Vec::new() };
        let disabling = old & EN != 0 && value & EN == 0;
        let transferring = self.serving == Some(x)
            || channel.memory_to_memory() && channel.ndt != 0 && !channel.is_suspended();
        if disabling && transferring {
            // A memory-to-memory channel transfers until its last item.
            return Err(PeripheralFault::Unmodelled {
                what: "a DMA channel disabled while it transfers",
            });
        }
        let channel = &mut self.channels[x];
        if disabling && channel.ndt != 0 {
            channel.stopped = true;
        }
        if enabling {
            channel.restart();
            channel.lines = lines;
            channel.ready_from = 0;
            channel.block = channel.ndt;
            blocks.iter_mut().for_each(Blocks::start);
        }
        channel.blocks = blocks;
        channel.ccr = value;
        if channel.blocks.is_some() && channel.ndt == 0 {
            // PY32F032 Reference Manual (Chinese) V0.3 section 11.4.3: hardware
            // clears EN with nothing to transfer.
            channel.ccr &= !EN;
        }
        Ok(())
    }

    /// What the DMA tells the DMAMUX and the peripherals, unless its routing
    /// is fixed.
    fn routes<'a>(&self, cx: &'a mut BusCx) -> Option<&'a mut dmamux::Routes> {
        (!self.fixed).then(|| &mut cx.shared_mut::<Shared>().dma)
    }

    /// The request lines that are routed to channel `x`, as they are when the
    /// channel is enabled: on the STM32C0 by DMAMUX channel x - 1.
    fn line(&self, x: usize, cx: &BusCx) -> Result<Vec<usize>, PeripheralFault> {
        if self.fixed {
            let lines = self.lines.iter().enumerate();
            return Ok(lines.filter(|(_, known)| known.id as usize == x).map(|(y, _)| y).collect());
        }
        let routes = &cx.shared::<Shared>().dma;
        let line = routes.lines.get(x).copied().flatten();
        let others = self.channels.iter().enumerate().filter(|&(y, c)| y != x && c.enabled());
        let serving = |(y, channel): (usize, &Channel)| {
            !channel.memory_to_memory() && routes.lines.get(y) == Some(&line)
        };
        if line.is_some() && others.clone().any(serving) {
            // Section 12.4.4: "A same non-null DMAREQ_ID cannot be programmed
            // to different x and y DMAMUX request multiplexer channels",
            // unless their DMA channels are never active at once.
            return Err(PeripheralFault::Unmodelled {
                what: "a DMA channel enabled for a request line that another enabled channel \
                       serves",
            });
        }
        Ok(self.lines.iter().position(|known| Some(known.id) == line).into_iter().collect())
    }

    /// Drive each line's ready signal where it changed: high while an enabled
    /// channel with items left serves the line. Tell the other peripherals how
    /// many items are left, too.
    fn drive_ready(&mut self, cx: &mut BusCx) {
        let left = self.channels.iter().map(|channel| channel.ndt);
        if !cx.shared::<Shared>().dma.left.iter().copied().eq(left.clone())
            && let Some(routes) = self.routes(cx)
        {
            routes.left.clear();
            routes.left.extend(left);
        }
        for (index, line) in self.lines.iter_mut().enumerate() {
            let serves = |channel: &Channel| channel.lines.contains(&index);
            let waiting = self.channels.iter().any(|c| c.enabled() && c.ndt != 0 && serves(c));
            line.drive_ready(waiting, cx);
        }
        self.progress_publish(cx);
    }

    /// Tell the peripherals what the channels that serve their requests have
    /// done, where the requests are fixed: see [`dmamux::Routes::fixed`].
    fn progress_publish(&self, cx: &mut BusCx) {
        if !self.fixed {
            return;
        }
        for (y, line) in self.lines.iter().enumerate() {
            let channels = self.channels.iter().enumerate();
            let serving = channels.clone().find(|(_, c)| c.enabled() && c.lines.contains(&y));
            let progress = serving.map(|(x, channel)| {
                let serving = self.under_way.filter(|serving| serving.channel == x);
                Progress { left: channel.ndt, serving, is_followed: false }
            });
            progress_tell(&line.signal, progress, cx);
        }
    }

    /// Tell the gate whether closing it would stop a transfer.
    fn tell_gate(&self, cx: &mut BusCx) {
        let working = self.channels.iter().any(|channel| channel.enabled() && channel.ndt != 0);
        let hold = if working { Hold::Working("a DMA") } else { Hold::Idle };
        gate::hold_tell(self.gate, hold, cx);
    }

    /// Tell RCC and the DMAMUX which channels are enabled.
    fn publish_enabled(&self, cx: &mut BusCx) {
        let enabled = self.channels.iter().enumerate().filter(|(_, channel)| channel.enabled());
        let enabled = enabled.fold(0, |bits, (x, _)| bits | 1 << x);
        // The DMAMUX keeps a channel's request line while it is enabled.
        if cx.shared::<Shared>().dma.enabled != enabled
            && let Some(routes) = self.routes(cx)
        {
            routes.enabled = enabled;
        }
        self.tell_gate(cx);
    }

    /// Acknowledge the request that channel `x` serves, as the DMA grants
    /// it, so that the peripheral releases it (section 11.4.3). Two requests
    /// at once on a channel that ORs them are refused: RM0316 rev 10 section
    /// 13.3.2 has "only one request must be enabled at a time".
    fn acknowledge(&mut self, x: usize, cx: &mut BusCx) -> Result<(), &'static str> {
        let high = |&&line: &&usize| cx.nets.level(self.lines[line].request) == Level::High;
        let channel = &self.channels[x];
        if channel.ndt > 1 && channel.blocks.is_some_and(|blocks| blocks.is_bulk()) {
            return Ok(());
        }
        let requesting: Vec<_> = channel.lines.iter().filter(high).copied().collect();
        if requesting.len() > 1 {
            return Err("two DMA requests at once on one channel");
        }
        for line in requesting {
            self.lines[line].acknowledge(cx);
        }
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some((x, register)) = self.channel_register(offset) else {
            return match offset {
                // Read-only.
                reg::ISR => Ok(()),
                reg::IFCR => self.ifcr_write(value),
                offset => Err(self.names.no_model(offset)),
            };
        };
        if register == reg::CCR {
            return self.ccr_write(x, value, cx);
        }
        let channel = &mut self.channels[x];
        let old = match register {
            reg::CNDTR => channel.ndt,
            blocks::CCCFGR => channel.blocks.as_ref().map_or(0, Blocks::cccfgr),
            reg::CPAR => channel.cpar,
            _ => channel.cmar,
        };
        if channel.enabled() {
            if value != old {
                // Sections 11.6.4 to 11.6.6: "It must not be written when the
                // channel is enabled".
                return Err(PeripheralFault::Unmodelled {
                    what: "a change of DMA_CNDTRx, DMA_CPARx, DMA_CMARx or DMA_CCCFGRx while EN is \
                           set",
                });
            }
            return Ok(());
        }
        match register {
            reg::CNDTR => {
                if value > 0xFFFF {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of DMA_CNDTRx",
                    });
                }
                channel.ndt = value;
                channel.programmed = value;
                channel.stopped = false;
            }
            blocks::CCCFGR => {
                if let Some(blocks) = &mut channel.blocks {
                    blocks.cccfgr_write(value)?;
                }
            }
            reg::CPAR => channel.cpar = value,
            _ => channel.cmar = value,
        }
        Ok(())
    }

    fn access_check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a DMA with its clock disabled in RCC",
            });
        }
        if size != Size::Word {
            // Section 11.6: "The DMA registers have to be accessed by words
            // (32-bit)."
            return Err(PeripheralFault::Unmodelled {
                what: "a byte or halfword access to a DMA register",
            });
        }
        Ok(())
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requested = |(_, channels): &&(u32, Range<usize>)| {
            self.channels[channels.clone()].iter().any(|channel| channel.interrupt(cycle))
        };
        self.irqs.iter().filter(requested).fold(0, |lines, (irq, _)| lines | 1 << irq)
    }

    /// The channels that request interrupt `line` at `cycle`, one bit each
    /// from the line's first. SYSCFG_ITLINE10 shows channels 2 and 3 so, as
    /// DMA1_CH2 and DMA1_CH3 at bits 0 and 1 (RM0490 rev 6 section 9.1.14).
    pub fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        let of_line = self.irqs.iter().find(|&&(irq, _)| irq == line);
        let channels = of_line.map_or(0..0, |(_, channels)| channels.clone());
        self.channels[channels]
            .iter()
            .enumerate()
            .filter(|(_, channel)| channel.interrupt(cycle))
            .fold(0, |bits, (index, _)| bits | 1 << index)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.access_check(size, cx).and_then(|()| self.register(addr - self.base))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let written = self.access_check(size, cx);
        let written = written.and_then(|()| self.register_write(addr - self.base, value, cx));
        written?;
        self.drive_ready(cx);
        self.publish_enabled(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        Regs::interrupt_sources(self, line, cycle)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let levels: Vec<bool> = self.lines.iter().map(|line| line.level).collect();
        self.clone_from(initial);
        for (line, level) in self.lines.iter_mut().zip(levels) {
            line.keep(level, cx);
        }
        self.drive_ready(cx);
        self.publish_enabled(cx);
        Ok(())
    }
}

mod blocks;
#[cfg(feature = "stm32f4")]
pub mod f4;
#[cfg(feature = "stm32u5")]
pub mod u5;

#[cfg(all(test, feature = "stm32c0"))]
mod gate_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod spi_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod tests;
#[cfg(all(test, feature = "stm32c0"))]
mod timer_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod usart_tests;
