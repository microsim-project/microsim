//! The DMA request multiplexer, DMAMUX, as on the STM32C0: RM0490 rev 6
//! chapter 12.
//!
//! Each of its request line multiplexer channels picks the DMA request line
//! that a DMA channel serves: channel x that of DMA channel x + 1.
//!
//! A register file, as nothing in it changes over time. The registers keep
//! what firmware writes, and a request line is checked when it is chosen:
//! one that table 49 reserves, or that belongs to a peripheral the chip does
//! not have, is a fault. The choice goes to the DMA through [`Routes`], and
//! a peripheral's request reaches it on a signal of its own, such as
//! `USART1_TX_DMA` (see [`request_signal`]). The USARTs, SPI1, I2C1 and the
//! timers TIM1, TIM3, TIM16 and TIM17 make requests. The other peripherals
//! refuse their DMA enables. The DMA answers a timer on two more signals,
//! named by [`acknowledge_of`] and [`ready_of`].
//!
//! Not modelled, and a fault: the synchronisation of requests (SE), event
//! generation (EGE) and the request generator (GE), and accesses with the
//! clock disabled in RCC. Without them the overrun flags in DMAMUX_CSR and
//! DMAMUX_RGSR never rise, so the DMAMUX requests no interrupt.

use std::collections::BTreeMap;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    /// DMAMUX_CxCR is at `C0CR + 4 * x`.
    pub const C0CR: u32 = 0x00;
    pub const CSR: u32 = 0x80;
    pub const CFR: u32 = 0x84;
    /// DMAMUX_RGxCR is at `RG0CR + 4 * x`.
    pub const RG0CR: u32 = 0x100;
    pub const RGSR: u32 = 0x140;
    pub const RGCFR: u32 = 0x144;
}

// DMAMUX_CxCR, section 12.6.1.
pub const DMAREQ_ID: u32 = 0x3F;
pub const SOIE: u32 = 1 << 8;
pub const EGE: u32 = 1 << 9;
pub const SE: u32 = 1 << 16;
pub const SPOL: u32 = 0b11 << 17;
pub const NBREQ: u32 = 0x1F << 19;
pub const SYNC_ID: u32 = 0x1F << 24;

// DMAMUX_RGxCR, section 12.6.4.
pub const SIG_ID: u32 = 0x1F;
pub const OIE: u32 = 1 << 8;
pub const GE: u32 = 1 << 16;
pub const GPOL: u32 = 0b11 << 17;
pub const GNBREQ: u32 = 0x1F << 19;

/// The request lines of table 49 that belong to a peripheral: the line, the
/// peripheral's name as RM0490 gives it to the chip's peripherals, and the
/// request. Lines 1 to 4 are the request generator's, and the others are
/// reserved.
const LINES: &[(u32, &str, &str)] = &[
    (5, "ADC", ""),
    (10, "I2C1", "RX"),
    (11, "I2C1", "TX"),
    (12, "I2C2", "RX"),
    (13, "I2C2", "TX"),
    (16, "SPI1", "RX"),
    (17, "SPI1", "TX"),
    (18, "SPI2", "RX"),
    (19, "SPI2", "TX"),
    (20, "TIM1", "CH1"),
    (21, "TIM1", "CH2"),
    (22, "TIM1", "CH3"),
    (23, "TIM1", "CH4"),
    (24, "TIM1", "TRGI_COM"),
    (25, "TIM1", "UP"),
    (26, "TIM2", "CH1"),
    (27, "TIM2", "CH2"),
    (28, "TIM2", "CH3"),
    (29, "TIM2", "CH4"),
    (30, "TIM2", "TRGI"),
    (31, "TIM2", "UP"),
    (32, "TIM3", "CH1"),
    (33, "TIM3", "CH2"),
    (34, "TIM3", "CH3"),
    (35, "TIM3", "CH4"),
    (36, "TIM3", "TRGI"),
    (37, "TIM3", "UP"),
    (40, "TIM15", "CH1"),
    (41, "TIM15", "CH2"),
    (42, "TIM15", "TRGI_COM"),
    (43, "TIM15", "UP"),
    (44, "TIM16", "CH1"),
    (45, "TIM16", "TRGI_COM"),
    (46, "TIM16", "UP"),
    (47, "TIM17", "CH1"),
    (48, "TIM17", "TRGI_COM"),
    (49, "TIM17", "UP"),
    (50, "USART1", "RX"),
    (51, "USART1", "TX"),
    (52, "USART2", "RX"),
    (53, "USART2", "TX"),
    (54, "USART3", "RX"),
    (55, "USART3", "TX"),
    (56, "USART4", "RX"),
    (57, "USART4", "TX"),
];

/// The signal that carries DMA request line `line` of table 49 from its
/// peripheral, such as `"USART1_TX_DMA"` for line 51. None for the request
/// generator's lines and the reserved ones.
pub fn request_signal(line: u32) -> Option<String> {
    let &(_, peripheral, request) = LINES.iter().find(|&&(known, ..)| known == line)?;
    Some(request_of(peripheral, request))
}

/// The request line of table 49 that carries `request` of `peripheral`, such as
/// 17 for `request_line("SPI1", "TX")`.
pub fn request_line(peripheral: &str, request: &str) -> Option<u32> {
    let line = LINES.iter().find(|&&(_, name, of)| (name, of) == (peripheral, request));
    line.map(|&(line, ..)| line)
}

/// The request lines of table 49 whose peripheral `chip` has, with their
/// signals.
pub fn request_lines(chip: &Description) -> impl Iterator<Item = (u32, String)> + '_ {
    let has = |name: &str| chip.peripherals.iter().any(|peripheral| peripheral.name == name);
    let lines = LINES.iter().filter(move |&&(_, name, _)| has(name));
    lines.filter_map(|&(line, ..)| Some((line, request_signal(line)?)))
}

/// The signal of a peripheral's DMA request, such as `"USART1_TX_DMA"` for
/// `request_of("USART1", "TX")`, or `"ADC_DMA"` for the only one of a
/// peripheral, `request_of("ADC", "")`.
pub fn request_of(peripheral: &str, request: &str) -> String {
    match request {
        "" => format!("{peripheral}_DMA"),
        request => format!("{peripheral}_{request}_DMA"),
    }
}

/// The signal on which the DMA acknowledges the request on `signal`, such as
/// `"TIM1_UP_DMA_ACK"` for `"TIM1_UP_DMA"`.
pub fn acknowledge_of(signal: &str) -> String {
    format!("{signal}_ACK")
}

/// The signal that is high while an enabled DMA channel with items left
/// serves the request on `signal`, such as `"TIM1_UP_DMA_READY"`.
pub fn ready_of(signal: &str) -> String {
    format!("{signal}_READY")
}

/// A peripheral's DMA requests, as it drives them: for TX and RX, on the
/// signals `<name>_TX_DMA` and `<name>_RX_DMA`, or others.
#[derive(Clone, Debug)]
pub struct Requests<const N: usize = 2> {
    /// The drivers, TX first, and what each last drove: None before the
    /// first time.
    drivers: [(DriverId, Option<bool>); N],
}

impl Requests {
    /// Add the drivers of the requests of the peripheral `name`.
    pub fn add(name: &str, cx: &mut Context) -> Self {
        Requests::named(name, ["TX", "RX"], cx)
    }
}

impl<const N: usize> Requests<N> {
    /// Add the drivers of the requests of the peripheral `name` that have the
    /// names `requests`.
    pub fn named(name: &str, requests: [&str; N], cx: &mut Context) -> Self {
        let mut driver = |request: &str| {
            let net = cx.signal(&request_of(name, request));
            (cx.sim.driver_add(net, INTERNAL), None)
        };
        Requests { drivers: requests.map(&mut driver) }
    }

    /// The drives of the requests whose level is not `[tx, rx]` already.
    pub fn changes(&mut self, levels: [bool; N]) -> Vec<(DriverId, Drive)> {
        let mut changes = Vec::new();
        for ((driver, driven), level) in self.drivers.iter_mut().zip(levels) {
            if *driven != Some(level) {
                *driven = Some(level);
                changes.push((*driver, if level { Drive::High } else { Drive::Low }));
            }
        }
        changes
    }
}

/// What the DMA and what routes its requests tell each other, in
/// [`crate::Shared`].
///
/// On the STM32C0 that is the DMAMUX, whose channel x feeds DMA channel x + 1.
// Not settled: RM0490 rev 6 section 12.4.3 says only that each DMAMUX channel
// "is connected and dedicated to a single channel of DMA controller", and
// section 11.3.2, "DMA request mapping", is empty. The model connects them in
// order, as their numbers suggest.
#[derive(Clone, Debug, Default)]
pub struct Routes {
    /// The request line that is routed to each DMA channel, from channel 1:
    /// the DMAMUX's DMAREQ_ID, and None for no line.
    pub lines: Vec<Option<u32>>,
    /// The DMA channels that are enabled, bit x - 1 for channel x.
    pub enabled: u32,
    /// The items that each DMA channel has left to move, from channel 1. Empty
    /// until the DMA is first written.
    pub left: Vec<u32>,
    /// The item that is under way, from when the DMA grants the request.
    pub serving: Option<Serving>,
    /// What the DMAs without a DMAMUX, whose channels serve fixed requests,
    /// have done: for each request signal that an enabled channel serves.
    pub fixed: BTreeMap<String, Progress>,
}

/// What the DMA channel that serves a peripheral's request has done.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    /// The items that the channel has left to move.
    pub left: u32,
    /// The channel's item that is under way, if one is.
    pub serving: Option<Serving>,
    /// Whether the channel goes on with another block after those items, as far
    /// as the U5's DMAs have more than one.
    pub is_followed: bool,
}

/// Tell the peripherals what the DMA channel that serves the request `signal`
/// has done, or None if none serves it, if they were told something else
/// before: see [`Routes::fixed`].
pub(crate) fn progress_tell(signal: &str, progress: Option<Progress>, cx: &mut BusCx) {
    if cx.shared::<Shared>().dma.fixed.get(signal) == progress.as_ref() {
        return;
    }
    let fixed = &mut cx.shared_mut::<Shared>().dma.fixed;
    match (fixed.get_mut(signal), progress) {
        (Some(known), Some(progress)) => *known = progress,
        (None, Some(progress)) => {
            fixed.insert(signal.to_owned(), progress);
        }
        (_, None) => {
            fixed.remove(signal);
        }
    }
}

/// An item that a DMA channel is moving.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Serving {
    /// The channel, 0 for channel 1.
    pub channel: usize,
    /// Whether it is the last of its block.
    pub last: bool,
    /// The items that the channel has to move after it, which in circular mode
    /// are the block's again after the last.
    pub left: u32,
}

impl Routes {
    /// The enabled channel that serves the request line `line`, 0 for channel
    /// 1.
    pub fn channel(&self, line: u32) -> Option<usize> {
        let serves = |x: usize| self.enabled >> x & 1 != 0 && self.lines[x] == Some(line);
        (0..self.lines.len()).find(|&x| serves(x))
    }

    /// What the enabled channel that serves the request on `signal` has done.
    /// On a chip with a DMAMUX, the request is the DMAMUX's line `line`.
    pub fn progress(&self, signal: &str, line: Option<u32>) -> Option<Progress> {
        if let Some(&progress) = self.fixed.get(signal) {
            return Some(progress);
        }
        let channel = self.channel(line?)?;
        let left = self.left.get(channel).copied()?;
        let serving = self.serving.filter(|serving| serving.channel == channel);
        Some(Progress { left, serving, is_followed: false })
    }
}

/// The request generator's lines, `dmamux_gen0_dma` to `dmamux_gen3_dma`.
const GENERATORS: std::ops::RangeInclusive<u32> = 1..=4;

/// The registers of the DMAMUX of a C011 or C031, with the reset values of
/// section 12.6.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "C0CR", offset: reg::C0CR, reset: Some(0) },
    ModelledRegister { name: "C1CR", offset: reg::C0CR + 4, reset: Some(0) },
    ModelledRegister { name: "C2CR", offset: reg::C0CR + 8, reset: Some(0) },
    ModelledRegister { name: "CSR", offset: reg::CSR, reset: Some(0) },
    ModelledRegister { name: "CFR", offset: reg::CFR, reset: Some(0) },
    ModelledRegister { name: "RG0CR", offset: reg::RG0CR, reset: Some(0) },
    ModelledRegister { name: "RG1CR", offset: reg::RG0CR + 4, reset: Some(0) },
    ModelledRegister { name: "RG2CR", offset: reg::RG0CR + 8, reset: Some(0) },
    ModelledRegister { name: "RG3CR", offset: reg::RG0CR + 12, reset: Some(0) },
    ModelledRegister { name: "RGSR", offset: reg::RGSR, reset: Some(0) },
    ModelledRegister { name: "RGCFR", offset: reg::RGCFR, reset: Some(0) },
];

/// Add the DMAMUX, with as many channels as its description has DMAMUX_CxCR
/// registers.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let dmamux = Dmamux::new(description, chip, cx.gate(&description.name));
    cx.shared.dma.lines = vec![None; dmamux.channels.len()];
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, dmamux);
}

/// The registers, which are all there is to the model.
pub struct Dmamux {
    base: u32,
    names: Names,
    gate: Gate,
    /// DMAMUX_CxCR, one per channel.
    channels: Vec<u32>,
    /// DMAMUX_RGxCR, one per request generator channel.
    generators: [u32; 4],
    /// The request lines of table 49 whose peripheral the chip has.
    lines: Vec<u32>,
}

impl Dmamux {
    fn new(description: &PeripheralDescription, chip: &Description, gate: Gate) -> Self {
        let count =
            (0..).take_while(|x| description.register(&format!("C{x}CR")).is_some()).count();
        let has = |name: &str| chip.peripherals.iter().any(|peripheral| peripheral.name == name);
        let lines = LINES.iter().filter(|(_, name, _)| has(name)).map(|&(line, ..)| line);
        Dmamux {
            base: description.base,
            names: Names::new(description),
            gate,
            channels: vec![0; count],
            generators: [0; 4],
            lines: GENERATORS.chain(lines).collect(),
        }
    }

    /// The register at `offset`, a multiple of 4, and what it reads.
    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        if let Some(x) = self.channel(offset) {
            return Ok(self.channels[x]);
        }
        if let Some(x) = self.generator(offset) {
            return Ok(self.generators[x]);
        }
        Ok(match offset {
            // No overrun flag rises: see the module's documentation.
            #[expect(
                clippy::match_same_arms,
                reason = "the registers read 0 for different reasons"
            )]
            reg::CSR | reg::RGSR => 0,
            // Write-only.
            reg::CFR | reg::RGCFR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// The channel whose DMAMUX_CxCR is at `offset`.
    fn channel(&self, offset: u32) -> Option<usize> {
        let x = usize::try_from((offset - reg::C0CR) / 4).ok()?;
        (x < self.channels.len()).then_some(x)
    }

    /// The request generator channel whose DMAMUX_RGxCR is at `offset`.
    fn generator(&self, offset: u32) -> Option<usize> {
        let x = usize::try_from(offset.checked_sub(reg::RG0CR)? / 4).ok()?;
        (x < self.generators.len()).then_some(x)
    }

    fn cxcr_write(&mut self, x: usize, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let fields = DMAREQ_ID | SOIE | EGE | SE | SPOL | NBREQ | SYNC_ID;
        if value & !fields != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of DMAMUX_CxCR" });
        }
        if value & SE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the synchronisation of DMA requests (DMAMUX_CxCR SE)",
            });
        }
        if value & EGE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the DMAMUX's event generation (DMAMUX_CxCR EGE)",
            });
        }
        let line = value & DMAREQ_ID;
        // Section 12.4.4: "The null value in the field DMAREQ_ID corresponds
        // to no DMA request line selected."
        if line != 0 && !self.lines.contains(&line) {
            return Err(PeripheralFault::Unmodelled {
                what: "a DMA request line that RM0490 rev 6 table 49 reserves, or whose \
                       peripheral the chip does not have",
            });
        }
        let line = (line != 0).then_some(line);
        let routes = &cx.shared::<Shared>().dma;
        if line != routes.lines[x] {
            if routes.enabled >> x & 1 != 0 {
                // Section 12.4.3: the DMAMUX channel is set up before its DMA
                // channel is enabled.
                return Err(PeripheralFault::Unmodelled {
                    what: "a change of DMAMUX_CxCR's request line while its DMA channel is \
                           enabled",
                });
            }
            cx.shared_mut::<Shared>().dma.lines[x] = line;
        }
        self.channels[x] = value;
        Ok(())
    }

    fn rgxcr_write(&mut self, x: usize, value: u32) -> Result<(), PeripheralFault> {
        if value & !(SIG_ID | OIE | GE | GPOL | GNBREQ) != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of DMAMUX_RGxCR" });
        }
        if value & GE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the DMAMUX request generator (DMAMUX_RGxCR GE)",
            });
        }
        self.generators[x] = value;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let clear = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        if let Some(x) = self.channel(offset) {
            return self.cxcr_write(x, value, cx);
        }
        if let Some(x) = self.generator(offset) {
            return self.rgxcr_write(x, value);
        }
        let channels = (1 << self.channels.len()) - 1;
        match offset {
            // Read-only.
            reg::CSR | reg::RGSR => Ok(()),
            // The flags they clear never rise.
            reg::CFR => clear(channels, "a reserved bit of DMAMUX_CFR"),
            reg::RGCFR => clear(0b1111, "a reserved bit of DMAMUX_RGCFR"),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn access_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a DMAMUX with its clock disabled in RCC",
            });
        }
        Ok(())
    }

    /// The register that holds `addr`, the shift to the access's lanes and
    /// a mask of them.
    fn lanes(&self, addr: u32, size: Size) -> (u32, u32, u32) {
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        let mask = match size {
            Size::Byte => 0xFF,
            Size::Half => 0xFFFF,
            Size::Word => 0xFFFF_FFFF,
        };
        (offset & !3, shift, mask)
    }

    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.access_check(cx)?;
        let (offset, shift, mask) = self.lanes(addr, size);
        Ok(self.register(offset)? >> shift & mask)
    }

    fn write_sized(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.access_check(cx)?;
        let (offset, shift, mask) = self.lanes(addr, size);
        // A narrower write keeps the register's other lanes. The clear
        // registers read 0, so it leaves their other bits 0.
        let old = self.register(offset)?;
        let value = old & !(mask << shift) | (value & mask) << shift;
        self.register_write(offset, value, cx)
    }
}

impl MemoryMapped for Dmamux {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.register_read(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.write_sized(addr, size, value, cx)
    }
}

/// Nothing here changes over time.
impl Peripheral for Dmamux {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.channels.fill(0);
        self.generators = [0; 4];
        Ok(())
    }

    /// "DMA1 and DMAMUX reset", as RCC_AHBRSTR's DMA1RST has it: no channel of
    /// the DMA is enabled after it either.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.channels.fill(0);
        self.generators = [0; 4];
        cx.shared_mut::<Shared>().dma.lines.fill(None);
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests;
