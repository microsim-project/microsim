//! The Chrom-ART accelerator of the STM32U575 and STM32U585, DMA2D: RM0456 rev
//! 7 chapter 19.
//!
//! It fills an area of memory with a colour, or copies one, and converts the
//! format of its pixels and blends two images on the way. An async peripheral
//! (see [`microsim_core::peripheral::task`]): `engine` has the function that
//! moves the pixels, and `pixel` what becomes of a pixel.
//!
//! It makes an access in each cycle of HCLK in which the bus takes it, of a
//! word where a line has one left at an aligned address, and otherwise of a
//! half-word or a byte. It reads the foreground before the background, and no
//! further ahead than it needs for the next pixel.
// TODO: measure the time of a transfer on hardware, and the order and the sizes
// of its accesses, of which the manual says nothing.
//!
//! Where the manual leaves something open, the model has:
//!
//! - The line of DMA2D_LWR counts from 1, so that 0 is none.
//! - A pixel whose alpha is 0 after blending is black, as the equation divides
//!   by its alpha.
//! - A channel that gets narrower in the output loses its low bits.
//! - A 24-bit CLUT has the alpha value 0xFF.
//! - The bytes are swapped (SB) in every mode, and the other settings of
//!   DMA2D_OPFCCR have no part in a copy without a conversion.
//! - A CLUT is closed to the core while it is loaded, and during a transfer
//!   that uses it. A read then gives 0.
// TODO: measure these on hardware.
//!
//! It gives the GPDMA no triggers: table 157 has them "Only available on
//! STM32U59x/5Ax products", and ST's HAL agrees, though table 139 has them
//! without that note.
//!
//! Not modelled, and a fault:
//!
//! - an entry of a CLUT that was never written, or was lost in Stop mode
//! - inverting the alpha value of a format that has none
//! - the reserved alpha mode
//! - addresses and line offsets that are not aligned with the format, where
//!   section 19.3.13 has no configuration error for them
//! - START together with ABORT
//! - Stop mode during a transfer

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};

use crate::gate::{Gate, Hold};
use crate::gtzc::{self, Source};
use crate::rcc::lanes;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

mod engine;
pub(crate) mod pixel;

use engine::{Job, Transfer};
use pixel::{Clut, Input, Output};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const ISR: u32 = 0x04;
    pub const IFCR: u32 = 0x08;
    pub const FGMAR: u32 = 0x0C;
    pub const FGOR: u32 = 0x10;
    pub const BGMAR: u32 = 0x14;
    pub const BGOR: u32 = 0x18;
    pub const FGPFCCR: u32 = 0x1C;
    pub const FGCOLR: u32 = 0x20;
    pub const BGPFCCR: u32 = 0x24;
    pub const BGCOLR: u32 = 0x28;
    pub const FGCMAR: u32 = 0x2C;
    pub const BGCMAR: u32 = 0x30;
    pub const OPFCCR: u32 = 0x34;
    pub const OCOLR: u32 = 0x38;
    pub const OMAR: u32 = 0x3C;
    pub const OOR: u32 = 0x40;
    pub const NLR: u32 = 0x44;
    pub const LWR: u32 = 0x48;
    pub const AMTCR: u32 = 0x4C;
    /// The foreground CLUT, and the background one after it.
    pub const CLUTS: u32 = 0x400;
    pub const END: u32 = 0xC00;
}

// DMA2D_CR, section 19.5.1.
pub const START: u32 = 1 << 0;
pub const SUSP: u32 = 1 << 1;
pub const ABORT: u32 = 1 << 2;
pub const LOM: u32 = 1 << 6;
pub const MODE: u32 = 0b111 << 16;
/// The interrupt enables, which are 8 above the flags.
const ENABLES: u32 = FLAGS << 8;

// DMA2D_ISR, section 19.5.2. DMA2D_IFCR has the bits at the same places.
pub const TEIF: u32 = 1 << 0;
pub const TCIF: u32 = 1 << 1;
pub const TWIF: u32 = 1 << 2;
pub const CAEIF: u32 = 1 << 3;
pub const CTCIF: u32 = 1 << 4;
pub const CEIF: u32 = 1 << 5;
const FLAGS: u32 = 0x3F;

// DMA2D_FGPFCCR and DMA2D_BGPFCCR, sections 19.5.8 and 19.5.10.
pub const CM: u32 = 0xF;
pub const CCM: u32 = 1 << 4;
pub const CLUT_START: u32 = 1 << 5;
pub const CS: u32 = 0xFF << 8;
pub const AM: u32 = 0b11 << 16;
/// This one and RBS are in DMA2D_OPFCCR too, section 19.5.14.
pub const AI: u32 = 1 << 20;
pub const RBS: u32 = 1 << 21;
pub const ALPHA: u32 = 0xFF << 24;
const PFCCR_BITS: u32 = ALPHA | RBS | AI | AM | CS | CLUT_START | CCM | CM;
/// DMA2D_OPFCCR's CM.
const OUTPUT_CM: u32 = 0b111;
pub const SB: u32 = 1 << 8;

/// DMA2D_AMTCR, section 19.5.23.
pub const EN: u32 = 1 << 0;
pub const DT: u32 = 0xFF << 8;

const BY: &str = "the DMA2D";
/// How many registers there are before the CLUTs.
const COUNT: usize = 20;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "IFCR", offset: reg::IFCR, reset: Some(0) },
    ModelledRegister { name: "FGMAR", offset: reg::FGMAR, reset: Some(0) },
    ModelledRegister { name: "FGOR", offset: reg::FGOR, reset: Some(0) },
    ModelledRegister { name: "BGMAR", offset: reg::BGMAR, reset: Some(0) },
    ModelledRegister { name: "BGOR", offset: reg::BGOR, reset: Some(0) },
    ModelledRegister { name: "FGPFCCR", offset: reg::FGPFCCR, reset: Some(0) },
    ModelledRegister { name: "FGCOLR", offset: reg::FGCOLR, reset: Some(0) },
    ModelledRegister { name: "BGPFCCR", offset: reg::BGPFCCR, reset: Some(0) },
    ModelledRegister { name: "BGCOLR", offset: reg::BGCOLR, reset: Some(0) },
    ModelledRegister { name: "FGCMAR", offset: reg::FGCMAR, reset: Some(0) },
    ModelledRegister { name: "BGCMAR", offset: reg::BGCMAR, reset: Some(0) },
    ModelledRegister { name: "OPFCCR", offset: reg::OPFCCR, reset: Some(0) },
    ModelledRegister { name: "OCOLR", offset: reg::OCOLR, reset: Some(0) },
    ModelledRegister { name: "OMAR", offset: reg::OMAR, reset: Some(0) },
    ModelledRegister { name: "OOR", offset: reg::OOR, reset: Some(0) },
    ModelledRegister { name: "NLR", offset: reg::NLR, reset: Some(0) },
    ModelledRegister { name: "LWR", offset: reg::LWR, reset: Some(0) },
    ModelledRegister { name: "AMTCR", offset: reg::AMTCR, reset: Some(0) },
];

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The value of `field` in `register`.
fn field(register: u32, field: u32) -> u32 {
    (register & field) >> field.trailing_zeros()
}

/// The bits that the register at `offset` has.
fn bits(offset: u32) -> Option<u32> {
    Some(match offset {
        reg::CR => MODE | ENABLES | LOM | ABORT | SUSP | START,
        reg::ISR | reg::IFCR => FLAGS,
        reg::FGPFCCR | reg::BGPFCCR => PFCCR_BITS,
        reg::FGCOLR | reg::BGCOLR => 0xFF_FFFF,
        reg::FGOR | reg::BGOR | reg::OOR | reg::LWR => 0xFFFF,
        reg::OPFCCR => RBS | AI | SB | OUTPUT_CM,
        reg::NLR => 0x3FFF_FFFF,
        reg::AMTCR => DT | EN,
        reg::FGMAR | reg::BGMAR | reg::FGCMAR | reg::BGCMAR | reg::OCOLR | reg::OMAR => u32::MAX,
        _ => return None,
    })
}

/// MODE, section 19.5.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Copy,
    Convert,
    Blend,
    Fill,
    /// Blending with a fixed foreground colour.
    FixedForeground,
    /// The same with a fixed background colour.
    FixedBackground,
}

impl Mode {
    fn of(cr: u32) -> Option<Mode> {
        Some(match field(cr, MODE) {
            0b000 => Mode::Copy,
            0b001 => Mode::Convert,
            0b010 => Mode::Blend,
            0b011 => Mode::Fill,
            0b100 => Mode::FixedForeground,
            0b101 => Mode::FixedBackground,
            _ => return None,
        })
    }

    /// Whether it reads each of the two images.
    fn reads(self) -> [bool; 2] {
        match self {
            Mode::Copy | Mode::Convert | Mode::FixedBackground => [true, false],
            Mode::Blend => [true, true],
            Mode::Fill => [false, false],
            Mode::FixedForeground => [false, true],
        }
    }

    /// Whether it blends.
    fn blends(self) -> bool {
        matches!(self, Mode::Blend | Mode::FixedForeground | Mode::FixedBackground)
    }
}

/// The registers, and the CLUTs.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    gate: Gate,
    /// What the gate was told last.
    told: Hold,
    /// What the GTZC has as secure and privileged, and so its accesses.
    source: Source,
    registers: [u32; COUNT],
    /// The CLUTs of the foreground and the background.
    cluts: [Clut; 2],
    /// [`dma2d_ram_losses`](crate::u5::State::dma2d_ram_losses) as it saw it
    /// last.
    losses: u32,
    /// What it does, while START is set.
    job: Option<Job>,
}

/// Add the DMA2D.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the DMA2D has an interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        gate: cx.gate(name),
        told: Hold::Idle,
        source: gtzc::securable(name).expect("the TZSC has the DMA2D"),
        registers: [0; COUNT],
        cluts: [Clut::default(), Clut::default()],
        losses: 0,
        job: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, engine::behaviour));
}

impl Regs {
    fn get(&self, offset: u32) -> u32 {
        self.registers[offset as usize / 4]
    }

    fn set(&mut self, offset: u32, value: u32) {
        self.registers[offset as usize / 4] = value;
    }

    /// Set flags in DMA2D_ISR.
    fn flag(&mut self, flags: u32) {
        self.registers[reg::ISR as usize / 4] |= flags;
    }

    /// The bits of the register at `offset` that are read-only for now: "Once
    /// the data transfer has started, this register is read-only".
    fn locked(&self, offset: u32) -> u32 {
        match (&self.job, offset) {
            (None, _) | (_, reg::AMTCR) => 0,
            (_, reg::CR) => MODE | LOM | START,
            (Some(Job::Clut { .. }), reg::FGPFCCR | reg::BGPFCCR) => CS | CCM | CLUT_START,
            // "This register can only be written when no transfer is ongoing."
            (Some(Job::Transfer(_)), _) | (_, reg::FGCMAR | reg::BGCMAR) => u32::MAX,
            (Some(Job::Clut { .. }), _) => 0,
        }
    }

    /// Take the new `value` of the register at `offset`, and start what it has
    /// started.
    fn register_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let locked = self.locked(offset);
        let value = self.get(offset) & locked | value & !locked;
        match offset {
            reg::ISR => {}
            reg::CR if self.job.is_some() => self.set(offset, value),
            reg::CR => {
                if value & (START | ABORT) == START | ABORT {
                    return undefined("starting and aborting a transfer of the DMA2D at once");
                }
                // ABORT and SUSP are reset "when the START bit is reset".
                let is_started = value & START != 0;
                self.set(offset, value & if is_started { !ABORT } else { !(ABORT | SUSP) });
                if is_started {
                    self.job = self.transfer()?.map(Box::new).map(Job::Transfer);
                    self.started(reg::CR, START);
                }
            }
            reg::FGPFCCR | reg::BGPFCCR => {
                self.set(offset, value);
                if self.job.is_none() && value & CLUT_START != 0 {
                    self.job = self.clut_load(usize::from(offset == reg::BGPFCCR));
                    self.started(offset, CLUT_START);
                }
            }
            _ => self.set(offset, value),
        }
        Ok(())
    }

    /// Clear `start` again if there was a configuration error.
    fn started(&mut self, offset: u32, start: u32) {
        if self.job.is_none() {
            self.flag(CEIF);
            self.set(offset, self.get(offset) & !start);
            self.set(reg::CR, self.get(reg::CR) & !SUSP);
        }
    }

    /// Whether an automatic loading of a CLUT can start: its address has to be
    /// "aligned with CCM" (section 19.3.13).
    fn clut_load(&self, layer: usize) -> Option<Job> {
        let pfccr = self.get([reg::FGPFCCR, reg::BGPFCCR][layer]);
        let address = self.get([reg::FGCMAR, reg::BGCMAR][layer]);
        let is_24_bit = pfccr & CCM != 0;
        let entries = field(pfccr, CS) + 1;
        let is_aligned = is_24_bit || address.is_multiple_of(4);
        is_aligned.then_some(Job::Clut { layer, address, entries, is_24_bit })
    }

    /// The transfer that the registers have, or `None` for a configuration
    /// error: "Configuration error detection" in section 19.3.13.
    fn transfer(&self) -> Result<Option<Transfer>, PeripheralFault> {
        let cr = self.get(reg::CR);
        let (pixels, lines) = (self.get(reg::NLR) >> 16, self.get(reg::NLR) & 0xFFFF);
        let Some(mode) = Mode::of(cr).filter(|_| pixels != 0 && lines != 0) else {
            return Ok(None);
        };
        let in_bytes = cr & LOM != 0;
        // The bytes between two lines. "When expressed in pixels, only LO[13:0]
        // is considered".
        let gap = |offset: u32, bits: u32| {
            let lo = self.get(offset);
            if in_bytes { lo } else { (lo & 0x3FFF) * bits / 8 }
        };

        let mut inputs = [None, None];
        for (layer, reads) in mode.reads().into_iter().enumerate() {
            let pfccr = self.get([reg::FGPFCCR, reg::BGPFCCR][layer]);
            if reads {
                let (mar, or) = [(reg::FGMAR, reg::FGOR), (reg::BGMAR, reg::BGOR)][layer];
                let Some(bits) = pixel::input_bits(pfccr & CM) else { return Ok(None) };
                let is_half_byte = bits == 4;
                let is_odd =
                    !pixels.is_multiple_of(2) || !in_bytes && !self.get(or).is_multiple_of(2);
                let address = self.get(mar);
                // The manual has no error for the address of the background in
                // this mode.
                let checks_address = mode != Mode::FixedForeground;
                let is_aligned = address.is_multiple_of(pixel::alignment(bits));
                if is_half_byte && is_odd || checks_address && !is_aligned {
                    return Ok(None);
                }
                inputs[layer] = Some(Area::new(address, bits, pixels, gap(or, bits))?);
            }
            // Blending converts the fixed colour too.
            if mode != Mode::Copy && (reads || mode.blends()) {
                Input::check(pfccr, !reads)?;
            }
        }

        let opfccr = self.get(reg::OPFCCR);
        let bits = match mode {
            // "The color mode programmed by CM[3:0] in DMA2D_FGPFCCR defines
            // the number of bits per pixel for both input and output."
            Mode::Copy => pixel::input_bits(self.get(reg::FGPFCCR) & CM),
            _ => pixel::output_bits(opfccr & OUTPUT_CM),
        };
        let Some(bits) = bits else { return Ok(None) };
        let (address, gap) = (self.get(reg::OMAR), gap(reg::OOR, bits));
        // The manual has no error for these two modes.
        let checks_address = !matches!(mode, Mode::Copy | Mode::FixedForeground);
        if checks_address && !address.is_multiple_of(pixel::alignment(bits)) {
            return Ok(None);
        }
        let swaps = opfccr & SB != 0;
        if swaps && (pixels % 2 != 0 || address % 2 != 0 || gap % 2 != 0) {
            return Ok(None);
        }
        if swaps && !(pixels * bits / 8).is_multiple_of(2) {
            return undefined("swapping the bytes of lines with an odd number of them (SB)");
        }
        let output = Area::new(address, bits, pixels, gap)?;
        let input = |layer: usize| {
            let pfccr = self.get([reg::FGPFCCR, reg::BGPFCCR][layer]);
            let colour = self.get([reg::FGCOLR, reg::BGCOLR][layer]);
            Input::new(pfccr, colour, !mode.reads()[layer], self.cluts[layer].clone())
        };
        Ok(Some(Transfer {
            mode,
            pixels,
            lines,
            areas: inputs,
            inputs: [input(0), input(1)],
            output,
            format: Output::new(opfccr),
            colour: self.get(reg::OCOLR),
            swaps,
        }))
    }

    /// What the job was has ended, with `flags` for it.
    fn end(&mut self, flags: u32, cx: &mut BusCx) {
        let Some(job) = self.job.take() else { return };
        let (offset, start) = match job {
            Job::Transfer(_) => (reg::CR, START),
            Job::Clut { layer, .. } => ([reg::FGPFCCR, reg::BGPFCCR][layer], CLUT_START),
        };
        self.set(offset, self.get(offset) & !start);
        self.set(reg::CR, self.get(reg::CR) & !(ABORT | SUSP));
        self.flag(flags);
        self.note(cx);
    }

    /// Whether the CLUT of `layer` is in use, and so closed to the core.
    fn is_clut_busy(&self, layer: usize) -> bool {
        match &self.job {
            None => false,
            Some(Job::Clut { layer: loaded, .. }) => *loaded == layer,
            Some(Job::Transfer(transfer)) => transfer.uses_clut(layer),
        }
    }

    /// The CLUT and the entry at `offset`.
    fn clut_at(offset: u32, size: Size) -> Result<(usize, usize), PeripheralFault> {
        // "supporting 8/16/32-bit accesses (except for CLUT accesses which are
        // 32-bit)" (section 19.2).
        if size != Size::Word {
            return undefined("an access to a CLUT of the DMA2D that is not of a word");
        }
        let entry = (offset - reg::CLUTS) as usize / 4;
        Ok((entry / pixel::ENTRIES, entry % pixel::ENTRIES))
    }

    /// Lose the CLUTs if a Stop mode switched their memory off since.
    fn settle(&mut self, cx: &BusCx) {
        let losses = cx.shared::<Shared>().u5.dma2d_ram_losses;
        if std::mem::replace(&mut self.losses, losses) != losses {
            self.cluts = Default::default();
        }
    }

    fn check(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the DMA2D with its clock disabled in RCC");
        }
        self.settle(cx);
        Ok(())
    }

    /// Tell the gate whether it is at work.
    fn note(&mut self, cx: &mut BusCx) {
        let hold = if self.job.is_some() { Hold::Working(BY) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }
}

/// An image in memory.
#[derive(Clone, Copy, Debug)]
struct Area {
    address: u32,
    /// The bits of a pixel, and the bytes of a line.
    bits: u32,
    line: u32,
    /// The bytes from the end of a line to the next one.
    gap: u32,
}

impl Area {
    fn new(address: u32, bits: u32, pixels: u32, gap: u32) -> Result<Area, PeripheralFault> {
        let alignment = pixel::alignment(bits);
        if !address.is_multiple_of(alignment) {
            return undefined("an address of the DMA2D that is not aligned with the colour mode");
        }
        if !gap.is_multiple_of(alignment) {
            return undefined("a line offset of the DMA2D in bytes that is no multiple of a pixel");
        }
        Ok(Area { address, bits, line: pixels * bits / 8, gap })
    }

    /// Go on to the next line.
    fn next(&mut self) {
        self.address = self.address.wrapping_add(self.line + self.gap);
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(cx)?;
        let offset = addr - self.base;
        if (reg::CLUTS..reg::END).contains(&offset) {
            let (layer, entry) = Regs::clut_at(offset, size)?;
            if self.is_clut_busy(layer) {
                self.flag(CAEIF);
                return Ok(0);
            }
            return self.cluts[layer].get(entry);
        }
        if bits(offset & !3).is_none() {
            return Err(self.names.no_model(offset & !3));
        }
        let (mask, shift) = lanes(offset, size);
        let value = if offset & !3 == reg::IFCR { 0 } else { self.get(offset & !3) };
        Ok((value & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(cx)?;
        let offset = addr - self.base;
        if (reg::CLUTS..reg::END).contains(&offset) {
            let (layer, entry) = Regs::clut_at(offset, size)?;
            if self.is_clut_busy(layer) {
                self.flag(CAEIF);
            } else {
                self.cluts[layer].set(entry, value);
            }
            return Ok(());
        }
        let (mask, shift) = lanes(offset, size);
        let offset = offset & !3;
        let Some(bits) = bits(offset) else { return Err(self.names.no_model(offset)) };
        let value = value << shift & mask;
        if value & !bits != 0 {
            return refused("setting a reserved bit in a register of the DMA2D");
        }
        if offset == reg::IFCR {
            self.set(reg::ISR, self.get(reg::ISR) & !value);
            return Ok(());
        }
        self.register_write(offset, self.get(offset) & !mask | value)?;
        self.note(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// Section 19.4.
    fn interrupts(&self, _: u64) -> u64 {
        let is_requested = self.get(reg::ISR) & self.get(reg::CR) >> 8 & FLAGS != 0;
        u64::from(is_requested) << self.irq
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.job.is_some() {
            return refused("Stop mode during a transfer of the DMA2D");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        self.losses = cx.shared::<Shared>().u5.dma2d_ram_losses;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
