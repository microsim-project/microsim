//! The DMA request multiplexer, DMAMUX, as on the STM32C0: RM0490 rev 6
//! chapter 12. Each of its request line multiplexer channels picks the DMA
//! request line that the DMA channel of the same number serves.
//!
//! A register file, as nothing in it changes over time. The registers keep
//! what firmware writes, and a request line is checked
//! when it is chosen: one that table 49 reserves, or that belongs to a
//! peripheral the chip does not have, is a fault. No peripheral that the
//! chip has makes DMA requests in the model yet, as each refuses its DMA
//! enable, so no request reaches the DMA.
//!
//! Not modelled, and a fault: the synchronisation of requests (SE), event
//! generation (EGE) and the request generator (GE), and accesses with the
//! clock disabled in RCC. Without them the overrun flags in DMAMUX_CSR and
//! DMAMUX_RGSR never rise, so the DMAMUX requests no interrupt.

use microsim_core::Fault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription};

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

/// The request lines of table 49 that belong to a peripheral, with the
/// peripheral's name as RM0490 gives it to the chip's peripherals. Lines 1 to
/// 4 are the request generator's, and the others are reserved.
const LINES: &[(u32, &str)] = &[
    (5, "ADC"),
    (10, "I2C1"),
    (11, "I2C1"),
    (12, "I2C2"),
    (13, "I2C2"),
    (16, "SPI1"),
    (17, "SPI1"),
    (18, "SPI2"),
    (19, "SPI2"),
    (20, "TIM1"),
    (21, "TIM1"),
    (22, "TIM1"),
    (23, "TIM1"),
    (24, "TIM1"),
    (25, "TIM1"),
    (26, "TIM2"),
    (27, "TIM2"),
    (28, "TIM2"),
    (29, "TIM2"),
    (30, "TIM2"),
    (31, "TIM2"),
    (32, "TIM3"),
    (33, "TIM3"),
    (34, "TIM3"),
    (35, "TIM3"),
    (36, "TIM3"),
    (37, "TIM3"),
    (40, "TIM15"),
    (41, "TIM15"),
    (42, "TIM15"),
    (43, "TIM15"),
    (44, "TIM16"),
    (45, "TIM16"),
    (46, "TIM16"),
    (47, "TIM17"),
    (48, "TIM17"),
    (49, "TIM17"),
    (50, "USART1"),
    (51, "USART1"),
    (52, "USART2"),
    (53, "USART2"),
    (54, "USART3"),
    (55, "USART3"),
    (56, "USART4"),
    (57, "USART4"),
];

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
        let lines = LINES.iter().filter(|(_, name)| has(name)).map(|&(line, _)| line);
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
    fn register(&self, offset: u32) -> Result<u32, Fault> {
        if let Some(x) = self.channel(offset) {
            return Ok(self.channels[x]);
        }
        if let Some(x) = self.generator(offset) {
            return Ok(self.generators[x]);
        }
        Ok(match offset {
            // No overrun flag rises: see the module's documentation.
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

    fn write_cxcr(&mut self, x: usize, value: u32) -> Result<(), Fault> {
        let fields = DMAREQ_ID | SOIE | EGE | SE | SPOL | NBREQ | SYNC_ID;
        if value & !fields != 0 {
            return Err(Fault::Unmodelled { what: "a reserved bit of DMAMUX_CxCR" });
        }
        if value & SE != 0 {
            return Err(Fault::Unmodelled {
                what: "the synchronisation of DMA requests (DMAMUX_CxCR SE)",
            });
        }
        if value & EGE != 0 {
            return Err(Fault::Unmodelled {
                what: "the DMAMUX's event generation (DMAMUX_CxCR EGE)",
            });
        }
        let line = value & DMAREQ_ID;
        // Section 12.4.4: "The null value in the field DMAREQ_ID corresponds
        // to no DMA request line selected."
        if line != 0 && !self.lines.contains(&line) {
            return Err(Fault::Unmodelled {
                what: "a DMA request line that RM0490 rev 6 table 49 reserves, or whose \
                       peripheral the chip does not have",
            });
        }
        self.channels[x] = value;
        Ok(())
    }

    fn write_rgxcr(&mut self, x: usize, value: u32) -> Result<(), Fault> {
        if value & !(SIG_ID | OIE | GE | GPOL | GNBREQ) != 0 {
            return Err(Fault::Unmodelled { what: "a reserved bit of DMAMUX_RGxCR" });
        }
        if value & GE != 0 {
            return Err(Fault::Unmodelled {
                what: "the DMAMUX request generator (DMAMUX_RGxCR GE)",
            });
        }
        self.generators[x] = value;
        Ok(())
    }

    fn write_register(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        let clear = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(Fault::Unmodelled { what }) } else { Ok(()) }
        };
        if let Some(x) = self.channel(offset) {
            return self.write_cxcr(x, value);
        }
        if let Some(x) = self.generator(offset) {
            return self.write_rgxcr(x, value);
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

    fn check_access(&self, cx: &mut BusCx) -> Result<(), Fault> {
        if !self.gate.is_on(cx) {
            return Err(Fault::Unmodelled { what: "a DMAMUX with its clock disabled in RCC" });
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

    fn read_register(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        self.check_access(cx)?;
        let (offset, shift, mask) = self.lanes(addr, size);
        Ok(self.register(offset)? >> shift & mask)
    }

    fn write_sized(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Fault> {
        self.check_access(cx)?;
        let (offset, shift, mask) = self.lanes(addr, size);
        // A narrower write keeps the register's other lanes. The clear
        // registers read 0, so it leaves their other bits 0.
        let old = self.register(offset)?;
        let value = old & !(mask << shift) | (value & mask) << shift;
        self.write_register(offset, value)
    }
}

impl MemoryMapped for Dmamux {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        self.read_register(addr, size, cx).map_err(|fault| self.names.name(fault))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        self.write_sized(addr, size, value, cx).map_err(|fault| self.names.name(fault))
    }
}

/// Nothing here changes over time.
impl Peripheral for Dmamux {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), Fault> {
        self.channels.fill(0);
        self.generators = [0; 4];
        Ok(())
    }
}

#[cfg(test)]
mod tests;
