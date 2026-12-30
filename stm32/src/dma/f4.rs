//! The DMA controllers of the STM32F4: RM0383 rev 4 chapter 9. Each has eight
//! streams, which move a block of data between a peripheral and memory through
//! a FIFO of four words of their own.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`]. A DMA has two bus masters that work at the same
//! time, its peripheral port and its memory port (section 9.3.1). The function
//! runs both, as one state machine: each acts on what the other left in the
//! FIFOs, often at the same cycle, which two tasks would have to tell each
//! other.
//!
//! Each port has an arbiter, which picks the stream with the highest priority,
//! PL and then the lowest number (section 9.3.4). CHSEL picks the peripheral
//! request that a stream serves, of those in tables 27 and 28. A
//! memory-to-memory stream, on DMA2 only, reads from DMA_SxPAR without a
//! request.
//!
//! In direct mode the data go through the FIFO one item at a time, with PSIZE
//! for both sizes. Towards a peripheral, a stream fetches the first item as it
//! is enabled, and the next as the peripheral takes one (section 9.3.12). With
//! DMDIS the FIFO gathers up to the threshold FTH before the memory port
//! empties it, or is refilled once it is down to it, and data are packed or
//! unpacked between PSIZE and MSIZE, in bursts if MBURST and PBURST say so.
//!
//! DMA_SxNDTR counts the items at the peripheral port. HTIF rises once half
//! the data are at their destination, and TCIF when all are, which clears EN
//! unless CIRC or DBM is set. Then each port goes on to the next block as it is
//! done with its own accesses of the last, as on an STM32F411RET6: DMA_SxNDTR
//! starts again with the peripheral port, and a block that is not a multiple of
//! the threshold is not flushed at its end, but goes to memory with what
//! follows it. DBM swaps DMA_SxM0AR and DMA_SxM1AR as the memory port goes on,
//! and CT tells which is in use. Towards a peripheral, that is before the last
//! item is sent.
//!
//! Clearing EN lets the access under way end and what came from a peripheral go
//! to memory. EN reads 1 until then, and TCIF rises (section 9.3.14).
//!
//! FEIF rises when a peripheral requests and the FIFO has nothing for it, or no
//! room, and the request then waits. A peripheral that requests before the
//! stream is enabled does that, as the first item takes the memory port three
//! cycles (AN4031 rev 3 section 4.3). DMEIF is the like for direct mode without
//! MINC, while the last item is not in memory yet. A bus error sets TEIF and
//! stops the stream.
//!
//! The timing is that of AN4031 rev 3 section 3.1.1. At the peripheral port, a
//! cycle of arbitration, one for the address, two of PCLK for a peripheral on
//! an APB, and one to synchronise. At the memory port, and for a peripheral on
//! the AHB, a cycle each of arbitration, address and transfer. Another stream
//! may be arbitrated in the last cycle of an access (figure 16).
// TODO: measure on hardware, as neither manual settles it: at which of an
// access's cycles it takes effect (the model: the third, after the address),
// and how many bytes a FIFO holds in direct mode (the model: all 16).
//!
//! A stream does not start while its flags are set, which section 9.3.17 has
//! cleared first: EN stays 0, as on an STM32F411RET6, and it is a finding. So
//! is DMA2 writing to GPIO while another of its streams serves a peripheral on
//! APB2, which may repeat the write (ES0287 rev 6 section 2.2.11).
//!
//! RCC may stop the DMA's clock. With a stream at work that is a finding, and
//! the DMA goes on where it was when the clock is back.
//!
//! Not modelled, and a fault: the peripheral as flow controller, as SDIO's
//! model does not exist, a channel with no request, two enabled streams for one
//! request, two requests at once on a stream, a block or address that the
//! manual rules out, and what a port has no path to (AN4031 rev 3 section
//! 2.2.1): DMA1's peripheral port reaches only APB1, and its memory port no
//! peripheral. The CPU and the DMA do not wait for each other on the bus, and
//! flash takes no wait states.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::finding::Finding;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, BusError, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Level, NetId};

use super::{Line, Target};
use crate::clocks::Apb;
use crate::dmamux::{Progress, Serving};
use crate::gate::{Gate, Hold};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, dmamux};

pub mod reg {
    pub const LISR: u32 = 0x00;
    pub const HISR: u32 = 0x04;
    pub const LIFCR: u32 = 0x08;
    pub const HIFCR: u32 = 0x0C;
    /// DMA_SxCR is at `CR + STRIDE * x`, and the other registers of stream x
    /// after it.
    pub const CR: u32 = 0x10;
    pub const NDTR: u32 = 0x14;
    pub const PAR: u32 = 0x18;
    pub const M0AR: u32 = 0x1C;
    pub const M1AR: u32 = 0x20;
    pub const FCR: u32 = 0x24;
    pub const STRIDE: u32 = 0x18;
}

// DMA_SxCR, section 9.5.5.
pub const EN: u32 = 1 << 0;
pub const DMEIE: u32 = 1 << 1;
pub const TEIE: u32 = 1 << 2;
pub const HTIE: u32 = 1 << 3;
pub const TCIE: u32 = 1 << 4;
pub const PFCTRL: u32 = 1 << 5;
pub const DIR: u32 = 0b11 << 6;
/// DIR 01, memory to peripheral.
pub const TO_PERIPHERAL: u32 = 0b01 << 6;
/// DIR 10, memory to memory.
pub const MEMORY_TO_MEMORY: u32 = 0b10 << 6;
pub const CIRC: u32 = 1 << 8;
pub const PINC: u32 = 1 << 9;
pub const MINC: u32 = 1 << 10;
pub const PSIZE: u32 = 0b11 << 11;
pub const MSIZE: u32 = 0b11 << 13;
pub const PINCOS: u32 = 1 << 15;
pub const PL: u32 = 0b11 << 16;
pub const DBM: u32 = 1 << 18;
pub const CT: u32 = 1 << 19;
pub const PBURST: u32 = 0b11 << 21;
pub const MBURST: u32 = 0b11 << 23;
pub const CHSEL: u32 = 0b111 << 25;
/// Bits 31 to 28 and 20.
const CR_RESERVED: u32 = 0xF010_0000;
/// The interrupt enables, which are not protected while EN is set.
const CR_ENABLES: u32 = TCIE | HTIE | TEIE | DMEIE;

// DMA_SxFCR, section 9.5.10.
pub const FTH: u32 = 0b11;
pub const DMDIS: u32 = 1 << 2;
pub const FS: u32 = 0b111 << 3;
pub const FEIE: u32 = 1 << 7;
/// Its reset value but for FS: a threshold of half the FIFO.
const FCR_RESET: u32 = 0b01;

// DMA_LISR, section 9.5.1: the flags of stream 0. Those of stream x are
// `FLAGS_AT[x % 4]` bits up, in DMA_HISR for streams 4 to 7.
pub const FEIF: u32 = 1 << 0;
pub const DMEIF: u32 = 1 << 2;
pub const TEIF: u32 = 1 << 3;
pub const HTIF: u32 = 1 << 4;
pub const TCIF: u32 = 1 << 5;
const FLAGS: u32 = FEIF | DMEIF | TEIF | HTIF | TCIF;
pub const FLAGS_AT: [u32; 4] = [0, 6, 16, 22];

const STREAMS: usize = 8;
/// Section 9.3.12: "Each stream has an independent 4-word FIFO".
const FIFO: u32 = 16;
/// AN4031 rev 3 tables 4 and 5: a cycle of arbitration and one to compute the
/// address come before a transfer.
const GRANT: u64 = 2;

/// The registers of a DMA, with the reset values of section 9.5.
pub const REGISTERS: &[ModelledRegister] = &registers();

const fn registers() -> [ModelledRegister; 4 + 6 * STREAMS] {
    const NAMES: [[&str; 6]; STREAMS] = [
        ["S0CR", "S0NDTR", "S0PAR", "S0M0AR", "S0M1AR", "S0FCR"],
        ["S1CR", "S1NDTR", "S1PAR", "S1M0AR", "S1M1AR", "S1FCR"],
        ["S2CR", "S2NDTR", "S2PAR", "S2M0AR", "S2M1AR", "S2FCR"],
        ["S3CR", "S3NDTR", "S3PAR", "S3M0AR", "S3M1AR", "S3FCR"],
        ["S4CR", "S4NDTR", "S4PAR", "S4M0AR", "S4M1AR", "S4FCR"],
        ["S5CR", "S5NDTR", "S5PAR", "S5M0AR", "S5M1AR", "S5FCR"],
        ["S6CR", "S6NDTR", "S6PAR", "S6M0AR", "S6M1AR", "S6FCR"],
        ["S7CR", "S7NDTR", "S7PAR", "S7M0AR", "S7M1AR", "S7FCR"],
    ];
    const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
        ModelledRegister { name, offset, reset: Some(reset) }
    }
    let mut registers = [register("LISR", reg::LISR, 0); 4 + 6 * STREAMS];
    registers[1] = register("HISR", reg::HISR, 0);
    registers[2] = register("LIFCR", reg::LIFCR, 0);
    registers[3] = register("HIFCR", reg::HIFCR, 0);
    let mut index = 0;
    while index < 6 * STREAMS {
        let (x, y) = (index / 6, index % 6);
        let reset = if y == 5 { 0x21 } else { 0 };
        let offset = reg::CR + reg::STRIDE * x as u32 + 4 * y as u32;
        registers[4 + index] = register(NAMES[x][y], offset, reset);
        index += 1;
    }
    registers
}

/// The requests that a stream may serve on a channel: more than one where the
/// table lists several, and none where it has a dash.
type Requests = &'static [(&'static str, &'static str)];

/// RM0383 rev 4 table 27, the requests of DMA1: a row for each channel, with
/// streams 0 to 7. Those of the I2S extensions and of SDIO have no peripheral
/// with a model yet.
const DMA1_REQUESTS: [[Requests; STREAMS]; 8] = [
    [
        &[("SPI3", "RX")],
        &[("I2C1", "TX")],
        &[("SPI3", "RX")],
        &[("SPI2", "RX")],
        &[("SPI2", "TX")],
        &[("SPI3", "TX")],
        &[],
        &[("SPI3", "TX")],
    ],
    [
        &[("I2C1", "RX")],
        &[("I2C3", "RX")],
        &[],
        &[],
        &[],
        &[("I2C1", "RX")],
        &[("I2C1", "TX")],
        &[("I2C1", "TX")],
    ],
    [
        &[("TIM4", "CH1")],
        &[],
        &[("I2S3ext", "RX")],
        &[("TIM4", "CH2")],
        &[("I2S2ext", "TX")],
        &[("I2S3ext", "TX")],
        &[("TIM4", "UP")],
        &[("TIM4", "CH3")],
    ],
    [
        &[("I2S3ext", "RX")],
        &[("TIM2", "UP"), ("TIM2", "CH3")],
        &[("I2C3", "RX")],
        &[("I2S2ext", "RX")],
        &[("I2C3", "TX")],
        &[("TIM2", "CH1")],
        &[("TIM2", "CH2"), ("TIM2", "CH4")],
        &[("TIM2", "UP"), ("TIM2", "CH4")],
    ],
    [&[], &[], &[], &[], &[], &[("USART2", "RX")], &[("USART2", "TX")], &[]],
    [
        &[],
        &[],
        &[("TIM3", "CH4"), ("TIM3", "UP")],
        &[],
        &[("TIM3", "CH1"), ("TIM3", "TRGI")],
        &[("TIM3", "CH2")],
        &[],
        &[("TIM3", "CH3")],
    ],
    [
        &[("TIM5", "CH3"), ("TIM5", "UP")],
        &[("TIM5", "CH4"), ("TIM5", "TRGI")],
        &[("TIM5", "CH1")],
        &[("TIM5", "CH4"), ("TIM5", "TRGI")],
        &[("TIM5", "CH2")],
        &[("I2C3", "TX")],
        &[("TIM5", "UP")],
        &[("USART2", "RX")],
    ],
    [&[], &[], &[("I2C2", "RX")], &[("I2C2", "RX")], &[], &[], &[], &[("I2C2", "TX")]],
];

/// Table 28, those of DMA2.
const DMA2_REQUESTS: [[Requests; STREAMS]; 8] = [
    [
        &[("ADC1", "")],
        &[],
        &[],
        &[],
        &[("ADC1", "")],
        &[],
        &[("TIM1", "CH1"), ("TIM1", "CH2"), ("TIM1", "CH3")],
        &[],
    ],
    [&[]; STREAMS],
    [&[], &[], &[("SPI1", "TX")], &[("SPI5", "RX")], &[("SPI5", "TX")], &[], &[], &[]],
    [
        &[("SPI1", "RX")],
        &[],
        &[("SPI1", "RX")],
        &[("SPI1", "TX")],
        &[],
        &[("SPI1", "TX")],
        &[],
        &[],
    ],
    [
        &[("SPI4", "RX")],
        &[("SPI4", "TX")],
        &[("USART1", "RX")],
        &[("SDIO", "")],
        &[("SPI4", "RX")],
        &[("USART1", "RX")],
        &[("SDIO", "")],
        &[("USART1", "TX")],
    ],
    [
        &[],
        &[("USART6", "RX")],
        &[("USART6", "RX")],
        &[("SPI4", "RX")],
        &[("SPI4", "TX")],
        &[("SPI5", "TX")],
        &[("USART6", "TX")],
        &[("USART6", "TX")],
    ],
    [
        &[("TIM1", "TRGI")],
        &[("TIM1", "CH1")],
        &[("TIM1", "CH2")],
        &[("TIM1", "CH1")],
        &[("TIM1", "CH4"), ("TIM1", "TRGI"), ("TIM1", "COM")],
        &[("TIM1", "UP")],
        &[("TIM1", "CH3")],
        &[],
    ],
    [&[], &[], &[], &[], &[], &[("SPI5", "RX")], &[("SPI5", "TX")], &[]],
];

/// Add DMA1 or DMA2 of the STM32F411.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let (requests, second) = match description.name.as_str() {
        "DMA1" => (&DMA1_REQUESTS, false),
        "DMA2" => (&DMA2_REQUESTS, true),
        name => panic!("the STM32F4 has no {name}"),
    };
    let irqs = <[u32; STREAMS]>::try_from(description.interrupts.as_slice());
    let irqs = irqs.expect("a DMA has an interrupt for each stream");
    // One line for each request, whichever streams may serve it.
    let mut lines: Vec<Line> = Vec::new();
    let served = requests.map(|channel| {
        channel.map(|requests| {
            let signals =
                requests.iter().map(|&(peripheral, of)| dmamux::request_of(peripheral, of));
            let line = signals.map(|signal| {
                lines.iter().position(|line| line.signal == signal).unwrap_or_else(|| {
                    lines.push(Line::new(0, signal, cx));
                    lines.len() - 1
                })
            });
            line.collect()
        })
    });
    let registers = chip.peripherals.iter().flat_map(|p| &p.registers);
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        second,
        irqs,
        served,
        streams: std::array::from_fn(|_| Stream::default()),
        ports: [Port::default(), Port::default()],
        under_way: None,
        peripherals: Target::all(chip, |_, _| 0),
        gpio: chip.peripherals.iter().filter(|p| p.kind == "gpio").map(|p| p.base).collect(),
        dmar: registers.filter(|register| register.name == "DMAR").map(|r| r.address).collect(),
        lines,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// The index of a port's state, and the order in which the ports act at one
/// cycle.
const PERIPHERAL: usize = 0;
const MEMORY: usize = 1;

/// Run both ports.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let now = cx.now();
        cx.regs(|regs| regs.arrive(now));
        for port in [PERIPHERAL, MEMORY] {
            let due = cx.access(|regs, bus| match regs.due(port, bus) {
                Ok(due) => Some(due),
                Err(what) => {
                    bus.fault(PeripheralFault::Unmodelled { what });
                    None
                }
            });
            let Some(due) = due else { return };
            let Some(beat) = due else { continue };
            let answer = match beat.value {
                None => cx.bus_read(beat.addr, beat.size).await,
                Some(value) => cx.bus_write(beat.addr, beat.size, value).await.map(|()| 0),
            };
            cx.access(|regs, bus| regs.accessed(port, &beat, answer, bus));
        }
        let granted = cx.access(|regs, bus| {
            let granted = regs.arbitrate(bus);
            if let Err(what) = granted {
                bus.fault(PeripheralFault::Unmodelled { what });
            }
            granted.is_ok()
        });
        if !granted {
            return;
        }
        let (nets, cycles) = cx.regs(|regs| regs.waits(now));
        let mut waits: Vec<_> = nets.into_iter().map(|net| cx.changed(net)).collect();
        waits.push(cx.written());
        waits.extend(cycles.into_iter().map(|cycle| cx.until(cycle)));
        first(waits).await;
    }
}

/// An access that a port makes, one beat of a burst or a single one.
#[derive(Clone, Copy, Debug)]
struct Beat {
    stream: usize,
    addr: u32,
    size: Size,
    /// What to write, or None for a read.
    value: Option<u32>,
    /// The cycles it takes, and those that the last beat takes more, to
    /// synchronise with the APB.
    cycles: u64,
    sync: u64,
}

/// A port, and what it is at.
#[derive(Clone, Debug, Default)]
struct Port {
    work: Option<Work>,
    /// The stream it served last, and the last cycle of that.
    last: Option<(usize, u64)>,
}

/// What a port was granted, until its last beat has begun.
#[derive(Clone, Copy, Debug)]
struct Work {
    stream: usize,
    /// The cycle of the next beat, and how many are left.
    at: u64,
    beats: u32,
}

impl Port {
    /// Whether it is at work for stream `x` at `cycle`.
    fn serves(&self, x: usize, cycle: u64) -> bool {
        self.work.is_some_and(|work| work.stream == x)
            || self.last.is_some_and(|(stream, until)| stream == x && cycle <= until)
    }

    /// Whether its arbiter may grant it at `cycle`: from the last cycle of an
    /// access on (AN4031 rev 3 figure 16).
    fn is_free(&self, cycle: u64) -> bool {
        self.work.is_none() && self.last.is_none_or(|(_, until)| cycle >= until)
    }
}

/// One stream's registers, and where its transfer is.
#[derive(Clone, Debug)]
struct Stream {
    cr: u32,
    /// DMA_SxFCR without FS.
    fcr: u32,
    /// The items that the peripheral port has left in the block.
    left: u32,
    /// The number of items written to DMA_SxNDTR.
    programmed: u32,
    par: u32,
    /// DMA_SxM0AR and DMA_SxM1AR.
    mar: [u32; 2],
    /// Its flags, as those of stream 0 in DMA_LISR, and the cycle at which
    /// each last rose, by bit.
    flags: u32,
    raised_at: [u64; 6],
    /// The current peripheral and memory addresses.
    pa: u32,
    ma: u32,
    /// The bytes that the memory port has left in the block.
    memory_left: u32,
    fifo: VecDeque<u8>,
    /// What its source port has read, and the cycle at which the FIFO has it.
    arriving: VecDeque<(u64, u32, Size)>,
    /// Whether the memory port is emptying the FIFO, or filling it, as the
    /// threshold made it do.
    moving: bool,
    /// Whether EN was cleared, and only waits for what is under way.
    stopping: bool,
    /// Whether the request that waits now has raised FEIF or DMEIF.
    starved: bool,
    clashed: bool,
    /// The lines it serves, latched when it is enabled.
    lines: Vec<usize>,
}

impl Default for Stream {
    fn default() -> Self {
        Stream {
            cr: 0,
            fcr: FCR_RESET,
            left: 0,
            programmed: 0,
            par: 0,
            mar: [0; 2],
            flags: 0,
            raised_at: [0; 6],
            pa: 0,
            ma: 0,
            memory_left: 0,
            fifo: VecDeque::new(),
            arriving: VecDeque::new(),
            moving: false,
            stopping: false,
            starved: false,
            clashed: false,
            lines: Vec::new(),
        }
    }
}

/// The size that PSIZE or MSIZE gives as `bits`.
fn size_of(bits: u32) -> Size {
    match bits {
        0 => Size::Byte,
        1 => Size::Half,
        _ => Size::Word,
    }
}

/// The beats that MBURST or PBURST gives as `bits`.
fn beats_of(bits: u32) -> u32 {
    match bits {
        0 => 1,
        bits => 2 << bits,
    }
}

impl Stream {
    fn enabled(&self) -> bool {
        self.cr & EN != 0
    }

    fn to_peripheral(&self) -> bool {
        self.cr & DIR == TO_PERIPHERAL
    }

    fn memory_to_memory(&self) -> bool {
        self.cr & DIR == MEMORY_TO_MEMORY
    }

    fn direct(&self) -> bool {
        self.fcr & DMDIS == 0
    }

    fn circular(&self) -> bool {
        self.cr & CIRC != 0
    }

    fn priority(&self) -> u32 {
        (self.cr & PL) >> PL.trailing_zeros()
    }

    fn psize(&self) -> Size {
        size_of((self.cr & PSIZE) >> PSIZE.trailing_zeros())
    }

    fn msize(&self) -> Size {
        size_of((self.cr & MSIZE) >> MSIZE.trailing_zeros())
    }

    fn pburst(&self) -> u32 {
        beats_of((self.cr & PBURST) >> PBURST.trailing_zeros())
    }

    fn mburst(&self) -> u32 {
        beats_of((self.cr & MBURST) >> MBURST.trailing_zeros())
    }

    /// The bytes of a block.
    fn block(&self) -> u32 {
        self.programmed * self.psize().bytes()
    }

    /// FTH, in bytes.
    fn threshold(&self) -> u32 {
        ((self.fcr & FTH) + 1) * FIFO / 4
    }

    fn level(&self) -> u32 {
        self.fifo.len() as u32
    }

    /// The bytes the FIFO has room for, but for what is on its way there.
    fn room(&self) -> u32 {
        let arriving: u32 = self.arriving.iter().map(|(_, _, size)| size.bytes()).sum();
        FIFO - self.level() - arriving
    }

    /// DMA_SxNDTR. Section 9.5.6: in circular mode it is "reloaded
    /// automatically with the previously programmed value".
    fn ndtr(&self) -> u32 {
        if self.enabled() && self.circular() && self.left == 0 {
            self.programmed
        } else {
            self.left
        }
    }

    /// DMA_SxFCR, with FS as section 9.5.10 has it.
    fn fcr(&self) -> u32 {
        let status = match self.level() {
            0 => 0b100,
            FIFO => 0b101,
            level => level / 4,
        };
        self.fcr | status << FS.trailing_zeros()
    }

    fn raise(&mut self, flag: u32, cycle: u64) {
        self.flags |= flag;
        self.raised_at[flag.trailing_zeros() as usize] = cycle;
    }

    /// Whether an enabled flag has requested the interrupt by `cycle`: from
    /// the cycle after it rose.
    fn interrupt(&self, cycle: u64) -> bool {
        let enables = [
            (TCIF, self.cr & TCIE),
            (HTIF, self.cr & HTIE),
            (TEIF, self.cr & TEIE),
            (DMEIF, self.cr & DMEIE),
            (FEIF, self.fcr & FEIE),
        ];
        enables.into_iter().any(|(flag, enable)| {
            self.flags & flag != 0
                && enable != 0
                && self.raised_at[flag.trailing_zeros() as usize] < cycle
        })
    }

    /// Start a block at the peripheral port.
    fn peripheral_start(&mut self) {
        self.left = self.programmed;
        self.pa = self.par;
    }

    /// Start a block at the memory port, from the address that CT picks.
    fn memory_start(&mut self) {
        self.memory_left = self.block();
        self.ma = self.mar[usize::from(self.cr & (DBM | CT) == DBM | CT)];
    }

    /// The beats that the peripheral port would move for one request, if the
    /// FIFO allows: a burst, or a single one where the block has no whole one
    /// left (section 9.3.12). None if it has to wait, for the memory port or
    /// for good.
    fn at_peripheral(&self) -> Option<u32> {
        let beats = if self.left >= self.pburst() { self.pburst() } else { 1 };
        let bytes = beats * self.psize().bytes();
        let fits = if self.to_peripheral() { self.level() >= bytes } else { self.room() >= bytes };
        (self.enabled() && !self.stopping && self.left != 0 && fits).then_some(beats)
    }

    /// The beats that the memory port has to move now: None if there is
    /// nothing to do for it.
    fn at_memory(&self) -> Option<u32> {
        if !self.enabled() {
            return None;
        }
        let size = self.msize().bytes();
        let burst = self.mburst() * size;
        if self.to_peripheral() {
            if self.stopping || self.memory_left == 0 {
                return None;
            }
            if self.direct() {
                // Section 9.3.6: "It then reloads again the empty internal
                // FIFO with the next data".
                return (self.room() == FIFO).then_some(1);
            }
            let beats = if self.memory_left >= burst { self.mburst() } else { 1 };
            return (self.moving && self.room() >= beats * size).then_some(beats);
        }
        if self.level() >= burst && (self.direct() || self.moving || self.is_flushing()) {
            return Some(self.mburst());
        }
        // Section 9.3.12: "the remaining data to be transferred is managed in
        // single mode".
        (self.level() >= size && self.is_flushing()).then_some(1)
    }

    /// Whether nothing more comes from the peripheral port, so that the FIFO
    /// is emptied whatever its threshold.
    fn is_flushing(&self) -> bool {
        (self.left == 0 || self.stopping) && self.arriving.is_empty()
    }

    /// Follow the threshold. Section 9.3.6: "When the threshold level of the
    /// FIFO is reached, the contents of the FIFO are drained", and towards a
    /// peripheral, "When the level of the FIFO is lower than or equal to the
    /// predefined threshold level, the FIFO is fully reloaded".
    fn threshold_follow(&mut self) {
        let burst = self.mburst() * self.msize().bytes();
        if self.to_peripheral() {
            if FIFO - self.room() <= self.threshold() {
                self.moving = true;
            } else if self.room() < burst {
                self.moving = false;
            }
        } else if self.level() >= self.threshold() {
            self.moving = true;
        } else if self.level() < burst {
            self.moving = false;
        }
    }

    /// Take the bytes of an item of `size` off the FIFO.
    fn take(&mut self, size: Size) -> u32 {
        let bytes = self.fifo.drain(..size.bytes() as usize);
        (0..).zip(bytes).fold(0, |value, (i, byte)| value | u32::from(byte) << (8 * i))
    }

    /// Whether `done` bytes of the block reach half of it, where `before` did
    /// not.
    fn reaches_half(&self, before: u32, done: u32) -> bool {
        2 * before < self.block() && 2 * done >= self.block()
    }
}

/// The registers, the streams and the ports.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// Whether it is DMA2, whose ports reach more than DMA1's.
    second: bool,
    /// The interrupt of each stream.
    irqs: [u32; STREAMS],
    /// The lines that each stream serves on each channel, as indices into
    /// `lines`.
    served: [[Vec<usize>; STREAMS]; 8],
    streams: [Stream; STREAMS],
    ports: [Port; 2],
    /// The transfer that the peripheral port was granted, for the
    /// peripherals.
    under_way: Option<Serving>,
    /// The chip's peripherals as the DMA reaches them.
    peripherals: Vec<Target>,
    /// Where the GPIO ports are, and each timer's TIMx_DMAR.
    gpio: Vec<u32>,
    dmar: Vec<u32>,
    /// The requests in the DMA's table.
    lines: Vec<Line>,
}

impl Regs {
    /// Put what the ports have read by `cycle` in the FIFOs.
    fn arrive(&mut self, cycle: u64) {
        for stream in &mut self.streams {
            while stream.arriving.front().is_some_and(|&(at, ..)| at <= cycle) {
                let Some((_, value, size)) = stream.arriving.pop_front() else { break };
                stream.fifo.extend(&value.to_le_bytes()[..size.bytes() as usize]);
            }
        }
    }

    /// The APB that `port` reaches `addr` on, or None on the AHB.
    fn path(&self, port: usize, addr: u32) -> Result<Option<Apb>, &'static str> {
        let target = Target::at(&self.peripherals, addr);
        match (self.second, port, target.map(|target| target.apb)) {
            (false, PERIPHERAL, Some(Some(Apb::One))) => Ok(Some(Apb::One)),
            (false, PERIPHERAL, _) => Err("a transfer by DMA1's peripheral port off APB1"),
            (true, PERIPHERAL, Some(Some(Apb::One))) => {
                Err("a transfer by DMA2's peripheral port on APB1")
            }
            (true, PERIPHERAL, Some(Some(Apb::Two))) => Ok(Some(Apb::Two)),
            (_, _, None) | (true, _, Some(None)) => Ok(None),
            _ => Err("a transfer by a DMA's memory port with a peripheral it does not reach"),
        }
    }

    /// The access that `port` makes at this cycle, if it is time for one.
    fn due(&mut self, port: usize, cx: &mut BusCx) -> Result<Option<Beat>, &'static str> {
        let Some(work) = self.ports[port].work.filter(|work| work.at <= cx.cycle) else {
            return Ok(None);
        };
        let stream = &self.streams[work.stream];
        let (addr, size) = match port {
            PERIPHERAL => (stream.pa, stream.psize()),
            _ => (stream.ma, stream.msize()),
        };
        let writes = stream.to_peripheral() == (port == PERIPHERAL);
        let (cycles, sync) = match self.path(port, addr)? {
            None => (1, 0),
            Some(apb) => (2 * cx.shared::<Shared>().clocks.divider(apb), 1),
        };
        let value = writes.then(|| self.streams[work.stream].take(size));
        Ok(Some(Beat { stream: work.stream, addr, size, value, cycles, sync }))
    }

    /// `port` made the access `beat`, and the bus answered `answer`.
    fn accessed(
        &mut self,
        port: usize,
        beat: &Beat,
        answer: Result<u32, BusError>,
        cx: &mut BusCx,
    ) {
        let cycle = cx.cycle;
        let at = &mut self.ports[port];
        let Some(work) = at.work.as_mut() else { return };
        work.beats -= 1;
        work.at = cycle + beat.cycles;
        let last = work.beats == 0;
        if last || answer.is_err() {
            at.work = None;
            at.last = Some((beat.stream, cycle + beat.cycles + beat.sync - 1));
            if port == PERIPHERAL {
                self.under_way = None;
            }
        }
        let Ok(value) = answer else {
            return self.fail(beat.stream, cycle);
        };
        let stream = &mut self.streams[beat.stream];
        if beat.value.is_none() {
            // The FIFO has it once the access is over.
            let over = cycle + beat.cycles + if last { beat.sync } else { 0 };
            stream.arriving.push_back((over, value, beat.size));
        }
        let bytes = beat.size.bytes();
        let (before, done) = if port == PERIPHERAL {
            if stream.cr & PINC != 0 {
                // Section 9.5.5: PINCOS makes the offset 4.
                let offset = if stream.cr & PINCOS != 0 { 4 } else { bytes };
                stream.pa = stream.pa.wrapping_add(offset);
            }
            stream.left -= 1;
            let done = stream.block() - stream.left * bytes;
            (done - bytes, done)
        } else {
            if stream.cr & MINC != 0 {
                stream.ma = stream.ma.wrapping_add(bytes);
            }
            stream.memory_left -= bytes;
            let done = stream.block() - stream.memory_left;
            (done - bytes, done)
        };
        // Section 9.3.17: "Once half the data have been transferred on the AHB
        // destination port, the half-transfer flag (HTIF) is set".
        if beat.value.is_some() && stream.reaches_half(before, done) {
            stream.raise(HTIF, cycle);
        }
    }

    /// Stop stream `x` for an error at `cycle`, with whatever it had under way.
    /// Section 9.3.18: "the faulty stream is automatically disabled".
    fn fail(&mut self, x: usize, cycle: u64) {
        for port in &mut self.ports {
            port.work = port.work.filter(|work| work.stream != x);
        }
        self.under_way = self.under_way.filter(|serving| serving.channel != x);
        let stream = &mut self.streams[x];
        stream.raise(TEIF, cycle);
        stream.cr &= !EN;
        stream.stopping = false;
        stream.fifo.clear();
        stream.arriving.clear();
    }

    /// End the blocks and the streams that are done at `cycle`.
    fn settle(&mut self, cycle: u64) -> Result<(), &'static str> {
        for (x, stream) in self.streams.iter_mut().enumerate() {
            if !stream.enabled() {
                continue;
            }
            // Section 9.3.13: towards a peripheral, a transfer is complete as
            // DMA_SxNDTR reaches zero, and otherwise once the memory has all.
            let [sent, stored] = [stream.left == 0, stream.memory_left == 0];
            let over = if stream.to_peripheral() { sent } else { stored };
            if over && stream.programmed != 0 {
                stream.raise(TCIF, cycle);
            }
            if stream.circular() && stream.programmed != 0 {
                // Each port goes on by itself.
                if stored {
                    // Section 9.3.9: "at each end of transaction, the memory
                    // pointers are swapped".
                    if stream.cr & DBM != 0 {
                        stream.cr ^= CT;
                    }
                    stream.memory_start();
                }
                if sent && !stream.stopping {
                    stream.peripheral_start();
                }
            } else if over && stream.programmed != 0 {
                stream.moving = false;
                stream.cr &= !EN;
                stream.stopping = false;
                continue;
            }
            let at_work = self.ports.iter().any(|port| port.serves(x, cycle));
            if !stream.stopping || at_work || !stream.arriving.is_empty() {
                continue;
            }
            if !stream.to_peripheral() && !stream.fifo.is_empty() {
                if stream.level() < stream.msize().bytes() {
                    // Section 9.3.12: "memory is written with an undesired
                    // value".
                    return Err(
                        "a DMA stream disabled with less than an item of MSIZE in its FIFO",
                    );
                }
                continue;
            }
            stream.fifo.clear();
            stream.raise(TCIF, cycle);
            stream.cr &= !EN;
            stream.stopping = false;
        }
        Ok(())
    }

    /// Whether stream `x`'s peripheral requests.
    fn requested(&self, x: usize, cx: &BusCx) -> bool {
        let lines = &self.streams[x].lines;
        lines.iter().any(|&line| cx.nets.level(self.lines[line].request) == Level::High)
    }

    /// The stream that `port` serves next, with its beats, if one wants it.
    fn pick(&self, port: usize, cx: &BusCx) -> Option<(usize, u32)> {
        let wants = |(x, stream): (usize, &Stream)| {
            if self.ports[port].serves(x, cx.cycle) {
                return None;
            }
            let beats = match port {
                PERIPHERAL if !stream.memory_to_memory() && !self.requested(x, cx) => None,
                PERIPHERAL => stream.at_peripheral(),
                _ => stream.at_memory(),
            };
            beats.map(|beats| (x, beats))
        };
        // `max_by_key` takes the last of equals, so the numbers count down.
        let wanting = self.streams.iter().enumerate().rev().filter_map(wants);
        wanting.max_by_key(|&(x, _)| self.streams[x].priority())
    }

    /// End what is over at this cycle, raise the errors of the requests that
    /// have to wait, and grant the ports that are free.
    fn arbitrate(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        let cycle = cx.cycle;
        self.settle(cycle)?;
        for x in 0..STREAMS {
            let requested = self.requested(x, cx);
            self.request_check(x, requested, cycle);
            self.streams[x].threshold_follow();
        }
        for port in [PERIPHERAL, MEMORY] {
            if !self.ports[port].is_free(cycle) {
                continue;
            }
            let Some((x, beats)) = self.pick(port, cx) else { continue };
            self.burst_check(port, x, beats)?;
            if port == PERIPHERAL {
                self.acknowledge(x, cx)?;
                self.erratum_check(x, cx);
                let stream = &self.streams[x];
                let last = stream.left == beats;
                let left =
                    if last && stream.circular() { stream.programmed } else { stream.left - beats };
                self.under_way = Some(Serving { channel: x, last, left });
            }
            self.ports[port].work = Some(Work { stream: x, at: cycle + GRANT, beats });
        }
        self.publish(cx);
        Ok(())
    }

    /// Raise FEIF or DMEIF for a request to stream `x` that comes too soon.
    fn request_check(&mut self, x: usize, requested: bool, cycle: u64) {
        let [peripheral, memory] = [PERIPHERAL, MEMORY].map(|y| self.ports[y].serves(x, cycle));
        let stream = &mut self.streams[x];
        let waits = requested
            && stream.enabled()
            && !stream.stopping
            && !stream.memory_to_memory()
            && stream.left != 0
            && !peripheral;
        // Section 9.3.18: "A FIFO underrun condition is detected", or an
        // overrun. "The peripheral request is not acknowledged by the stream
        // until the overrun or underrun condition is cleared."
        let starved = waits && stream.at_peripheral().is_none();
        if starved && !stream.starved {
            stream.raise(FEIF, cycle);
        }
        stream.starved = starved;
        // Section 9.3.18: DMEIF is set in direct mode, from a peripheral and
        // without MINC, "when a DMA request occurs while the previous data have
        // not yet been fully transferred into the memory".
        let clashed = waits
            && stream.direct()
            && !stream.to_peripheral()
            && stream.cr & MINC == 0
            && (memory || !stream.fifo.is_empty());
        if clashed && !stream.clashed {
            stream.raise(DMEIF, cycle);
        }
        stream.clashed = clashed;
    }

    /// Refuse a burst that crosses a 1 KB boundary. Section 9.3.11:
    /// "otherwise an AHB error would be generated, that is not reported by the
    /// DMA registers".
    fn burst_check(&self, port: usize, x: usize, beats: u32) -> Result<(), &'static str> {
        let stream = &self.streams[x];
        let (addr, size, moves) = match port {
            PERIPHERAL => (stream.pa, stream.psize(), PINC),
            _ => (stream.ma, stream.msize(), MINC),
        };
        let last = addr.wrapping_add((beats - 1) * size.bytes());
        if stream.cr & moves != 0 && addr >> 10 != last >> 10 {
            return Err("a DMA burst that crosses a 1 KB boundary");
        }
        Ok(())
    }

    /// Acknowledge the request that stream `x` serves, as the DMA grants it.
    /// Two at once on a stream that ORs them are refused.
    fn acknowledge(&mut self, x: usize, cx: &mut BusCx) -> Result<(), &'static str> {
        let lines = self.streams[x].lines.iter().copied();
        let high = |&line: &usize| cx.nets.level(self.lines[line].request) == Level::High;
        let requesting: Vec<_> = lines.filter(high).collect();
        if requesting.len() > 1 {
            return Err("two DMA requests at once on one stream");
        }
        for line in requesting {
            self.lines[line].acknowledge(cx);
        }
        Ok(())
    }

    /// Report the erratum of ES0287 rev 6 section 2.2.11, as stream `x` is
    /// granted: "When the DMA2 is managing concurrent requests of AHB and APB2
    /// peripherals, the transfer on the AHB can be performed several times",
    /// which affects "DMA2 transfers to GPIO registers".
    fn erratum_check(&self, x: usize, cx: &mut BusCx) {
        let concurrent = (0..STREAMS).filter(|&y| y == x || self.requested(y, cx));
        let concurrent = concurrent.map(|y| &self.streams[y]).filter(|stream| stream.enabled());
        let (mut to_gpio, mut on_apb2) = (false, false);
        for stream in concurrent {
            let target = Target::at(&self.peripherals, stream.par);
            let gpio = target.is_some_and(|target| self.gpio.contains(&target.first));
            to_gpio |= gpio && stream.to_peripheral();
            on_apb2 |= target.is_some_and(|target| target.apb == Some(Apb::Two));
        }
        if to_gpio && on_apb2 {
            let by = "a DMA2 transfer to GPIO while it serves a peripheral on APB2";
            cx.report(Finding::erratum(cx.time(), by));
        }
    }

    /// What to wait for after `cycle`: the requests of the enabled streams,
    /// and the cycles at which something is due.
    fn waits(&self, cycle: u64) -> (Vec<NetId>, Vec<u64>) {
        let enabled = self.streams.iter().filter(|stream| stream.enabled());
        let nets = enabled.clone().flat_map(|stream| &stream.lines);
        let nets = nets.map(|&line| self.lines[line].request).collect();
        let arriving = enabled.filter_map(|stream| stream.arriving.front());
        let mut cycles: Vec<u64> = arriving.map(|&(at, ..)| at).collect();
        for port in &self.ports {
            cycles.extend(port.work.map(|work| work.at));
            // At the last cycle of an access for the other streams, and after
            // it for the same.
            let last = port.last.map(|(_, until)| until);
            cycles.extend(last.into_iter().flat_map(|until| [until, until + 1]));
        }
        cycles.retain(|&at| at > cycle);
        (nets, cycles)
    }

    /// Tell the peripherals which of their requests a stream waits for and
    /// what it has done, and the gate whether closing it would stop a stream.
    fn publish(&mut self, cx: &mut BusCx) {
        let mut working = false;
        for (index, line) in self.lines.iter_mut().enumerate() {
            let mut streams = self.streams.iter().enumerate();
            let serving = streams.find(|(_, s)| s.enabled() && s.lines.contains(&index));
            line.drive_ready(serving.is_some_and(|(_, stream)| stream.ndtr() != 0), cx);
            let fixed = &mut cx.shared_mut::<Shared>().dma.fixed;
            let Some((x, stream)) = serving else {
                fixed.remove(&line.signal);
                continue;
            };
            let under_way = self.under_way.filter(|serving| serving.channel == x);
            let progress = Progress { left: stream.ndtr(), serving: under_way, is_followed: false };
            match fixed.get_mut(&line.signal) {
                Some(known) => *known = progress,
                None => {
                    fixed.insert(line.signal.clone(), progress);
                }
            }
        }
        for stream in &self.streams {
            working |= stream.enabled() && stream.programmed != 0;
        }
        let hold = if working { Hold::Working("a DMA") } else { Hold::Idle };
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
    }

    // ---- registers ----

    /// The flags of the four streams from `from`, as DMA_LISR has them.
    fn flags(&self, from: usize) -> u32 {
        let streams = self.streams[from..].iter().zip(FLAGS_AT);
        streams.fold(0, |bits, (stream, at)| bits | stream.flags << at)
    }

    /// Clear flags of the four streams from `from`.
    fn flags_clear(&mut self, from: usize, value: u32) -> Result<(), &'static str> {
        // Section 9.5.3: bits 31 to 28 and 15 to 12 are reserved. So is a bit
        // between those of each stream, which ST's drivers write with them all
        // the same.
        if value & 0xF000_F000 != 0 {
            return Err("a reserved bit of DMA_LIFCR or DMA_HIFCR");
        }
        for (stream, at) in self.streams[from..].iter_mut().zip(FLAGS_AT) {
            stream.flags &= !(value >> at & FLAGS);
        }
        Ok(())
    }

    /// The stream and the register at `offset`, as `reg`'s offsets for stream
    /// 0 give it.
    fn stream_register(offset: u32) -> Option<(usize, u32)> {
        let from = offset.checked_sub(reg::CR)?;
        let x = (from / reg::STRIDE) as usize;
        (x < STREAMS).then_some((x, reg::CR + from % reg::STRIDE))
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        if let Some((x, register)) = Self::stream_register(offset) {
            let stream = &self.streams[x];
            return Ok(match register {
                reg::CR => stream.cr,
                reg::NDTR => stream.ndtr(),
                reg::PAR => stream.par,
                reg::M0AR => stream.mar[0],
                reg::M1AR => stream.mar[1],
                _ => stream.fcr(),
            });
        }
        Ok(match offset {
            reg::LISR => self.flags(0),
            reg::HISR => self.flags(4),
            // Write-only.
            reg::LIFCR | reg::HIFCR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let refused = |what| PeripheralFault::Unmodelled { what };
        let Some((x, register)) = Self::stream_register(offset) else {
            return match offset {
                // Read-only.
                reg::LISR | reg::HISR => Ok(()),
                reg::LIFCR => self.flags_clear(0, value).map_err(refused),
                reg::HIFCR => self.flags_clear(4, value).map_err(refused),
                offset => Err(self.names.no_model(offset)),
            };
        };
        let stream = &mut self.streams[x];
        let enabled = stream.enabled();
        match register {
            reg::CR => self.cr_write(x, value, cx).map_err(refused)?,
            reg::FCR => {
                if value & !(FEIE | FS | DMDIS | FTH) != 0 {
                    return Err(refused("a reserved bit of DMA_SxFCR"));
                }
                // Section 9.5.10: DMDIS and FTH are "protected and can be
                // written only if EN is '0'". FS is read-only.
                let writable = if enabled { FEIE } else { FEIE | DMDIS | FTH };
                stream.fcr = stream.fcr & !writable | value & writable;
            }
            // Sections 9.3.9 and 9.5.8: in double-buffer mode the address that
            // is not in use may be written, and a write of the other "sets an
            // error flag (TEIF) and the stream is automatically disabled".
            reg::M0AR | reg::M1AR if enabled && stream.cr & DBM != 0 => {
                let written = usize::from(register == reg::M1AR);
                if usize::from(stream.cr & CT != 0) == written {
                    self.fail(x, cx.cycle);
                } else {
                    stream.mar[written] = value;
                }
            }
            // Sections 9.5.6 to 9.5.9: the others are write-protected while EN
            // is set.
            _ if enabled => {}
            reg::NDTR => {
                if value > 0xFFFF {
                    return Err(refused("a reserved bit of DMA_SxNDTR"));
                }
                stream.left = value;
                stream.programmed = value;
            }
            reg::PAR => stream.par = value,
            reg::M0AR => stream.mar[0] = value,
            _ => stream.mar[1] = value,
        }
        Ok(())
    }

    fn cr_write(&mut self, x: usize, value: u32, cx: &mut BusCx) -> Result<(), &'static str> {
        if value & CR_RESERVED != 0 {
            return Err("a reserved bit of DMA_SxCR");
        }
        let stream = &mut self.streams[x];
        if !stream.enabled() {
            stream.cr = value & !EN;
            return if value & EN != 0 { self.enable(x, cx) } else { Ok(()) };
        }
        // Section 9.5.5: the rest is "protected and can be written only if EN
        // is '0'".
        stream.cr = stream.cr & !CR_ENABLES | value & CR_ENABLES;
        if value & EN == 0 {
            stream.stopping = true;
            // At once if nothing is under way.
            self.settle(cx.cycle)
        } else if stream.stopping {
            Err("a DMA stream enabled again before EN reads 0")
        } else {
            Ok(())
        }
    }

    /// Set stream `x`'s EN, with the rest of DMA_SxCR written.
    fn enable(&mut self, x: usize, cx: &mut BusCx) -> Result<(), &'static str> {
        let stream = &mut self.streams[x];
        let memory_to_memory = stream.memory_to_memory();
        if stream.cr & DIR == DIR {
            return Err("the reserved direction (11) in DMA_SxCR");
        }
        if memory_to_memory {
            if !self.second {
                // Section 9.3.6: "Only the DMA2 controller is able to perform
                // memory-to-memory transfers."
                return Err("a memory-to-memory transfer by DMA1");
            }
            if stream.cr & (CIRC | DBM) != 0 {
                // Section 9.3.16, table 34.
                return Err("a memory-to-memory transfer in circular or double-buffer mode");
            }
            // Sections 9.5.5 and 9.5.10.
            stream.cr &= !PFCTRL;
            stream.fcr |= DMDIS;
        }
        if stream.cr & PFCTRL != 0 {
            return Err("a peripheral as the flow controller of a DMA stream");
        }
        if stream.cr & DBM != 0 {
            stream.cr |= CIRC;
        }
        if stream.direct() {
            // Section 9.5.5: "In direct mode, MSIZE is forced by hardware to
            // the same value as PSIZE", and MBURST, PBURST and PINCOS to 0.
            let psize = (stream.cr & PSIZE) >> PSIZE.trailing_zeros();
            stream.cr &= !(MSIZE | MBURST | PBURST | PINCOS);
            stream.cr |= psize << MSIZE.trailing_zeros();
        } else if stream.cr & PBURST != 0 {
            stream.cr &= !PINCOS;
        }
        if stream.cr & PSIZE == PSIZE || stream.cr & MSIZE == MSIZE {
            return Err("a reserved size (11) in DMA_SxCR");
        }
        if !stream.direct() {
            let burst = stream.mburst() * stream.msize().bytes();
            if stream.mburst() > 1 && (burst > FIFO || !stream.threshold().is_multiple_of(burst)) {
                // Section 9.3.12, table 33: "a FIFO error (flag FEIFx …) is
                // generated when the stream is enabled, then the stream is
                // automatically disabled".
                stream.raise(FEIF, cx.cycle);
                return Ok(());
            }
        }
        stream.block_check()?;
        if stream.pburst() > 1 && self.dmar.contains(&stream.par) {
            // Sections 12.4.20 and 13.4.18 have the DMA write TIMx_DMAR once
            // for each register of the timer's burst, and do not say what
            // PBURST does to that.
            return Err("a DMA burst at the peripheral port to TIMx_DMAR");
        }
        let channel = (stream.cr & CHSEL) >> CHSEL.trailing_zeros();
        let lines = if memory_to_memory {
            Vec::new()
        } else {
            let lines = self.served[channel as usize][x].clone();
            if lines.is_empty() {
                return Err("a DMA stream on a channel that has no request for it");
            }
            lines
        };
        let taken = self.streams.iter().filter(|stream| stream.enabled());
        if taken.flat_map(|stream| &stream.lines).any(|line| lines.contains(line)) {
            return Err("a DMA stream enabled for a request that another enabled stream serves");
        }
        let stream = &mut self.streams[x];
        if stream.flags != 0 {
            // Section 9.3.17: "All the stream dedicated bits set in the status
            // register … from the previous data block DMA transfer should be
            // cleared before the stream can be re-enabled."
            let by = "a DMA stream enabled with its flags in DMA_LISR or DMA_HISR set";
            cx.report(Finding::busy(cx.time(), by));
            return Ok(());
        }
        stream.lines = lines;
        stream.cr |= EN;
        stream.fifo.clear();
        stream.moving = false;
        stream.starved = false;
        stream.clashed = false;
        stream.peripheral_start();
        stream.memory_start();
        Ok(())
    }

    fn access_check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a DMA with its clock disabled in RCC",
            });
        }
        if size != Size::Word {
            // Section 9.5: "The DMA registers have to be accessed by words (32
            // bits)."
            return Err(PeripheralFault::Unmodelled {
                what: "a byte or halfword access to a DMA register",
            });
        }
        Ok(())
    }
}

impl Stream {
    /// Refuse a block that the manual rules out.
    fn block_check(&self) -> Result<(), &'static str> {
        let (psize, msize) = (self.psize().bytes(), self.msize().bytes());
        // Section 9.3.6 has the addresses aligned to the data width.
        let targets = if self.cr & DBM != 0 { &self.mar[..] } else { &self.mar[..1] };
        if !self.par.is_multiple_of(psize) || targets.iter().any(|addr| !addr.is_multiple_of(msize))
        {
            return Err("a DMA address that is not aligned to its data size");
        }
        if !self.block().is_multiple_of(msize) {
            // Section 9.3.10, table 32.
            return Err("a DMA_SxNDTR that leaves the last item at the memory port incomplete");
        }
        let burst = self.pburst() * psize;
        if burst > FIFO {
            // Section 9.3.12: "the burst size multiplied by the data size must
            // not exceed the FIFO size".
            return Err("a DMA burst at the peripheral port larger than the FIFO");
        }
        if self.pburst() > 1 && burst == FIFO && self.fcr & FTH == 0b10 {
            // Section 9.3.12: "If (PBURST × PSIZE) = FIFO_SIZE (4 words),
            // FIFO_Threshold = 3/4 is forbidden".
            return Err("a DMA burst of 4 words at the peripheral port with a threshold of 3/4");
        }
        // Section 9.3.8: "DMA_SxNDTR = Multiple of ((Mburst beat) × (Msize)/
        // (Psize))", and "a multiple of the Peripheral burst size multiplied by
        // the peripheral data size", which is taken as whole bursts here too.
        let bursts = self.block().is_multiple_of(self.mburst() * msize)
            && self.block().is_multiple_of(burst);
        if self.circular() && !bursts {
            return Err("a DMA_SxNDTR in circular mode that is not a whole number of bursts");
        }
        Ok(())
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
        self.access_check(size, cx)?;
        self.register_write(addr - self.base, value, cx)?;
        self.publish(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.streams.iter().zip(self.irqs).filter(|(s, _)| s.interrupt(cycle));
        requested.fold(0, |lines, (_, irq)| lines | 1 << irq)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let levels: Vec<bool> = self.lines.iter().map(|line| line.level).collect();
        self.clone_from(initial);
        for (line, level) in self.lines.iter_mut().zip(levels) {
            line.keep(level, cx);
        }
        self.publish(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
