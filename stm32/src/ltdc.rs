//! The LCD-TFT display controller of the STM32U599 and STM32U5A9, LTDC: RM0456
//! rev 7 chapter 43.
//!
//! It fetches two layers from memory, blends them over a background, and drives
//! a display panel with a parallel RGB interface: 24 data lines, HSYNC, VSYNC,
//! DE and LCD_CLK.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]) in the domain
//! of its kernel clock, whose every cycle is one of LCD_CLK. `scan` counts the
//! pixels and makes the picture, and fetches what it needs, in bursts of 16
//! words, into the FIFOs of 64. `layer` has the formats and the blending, and
//! `lines` the outputs with their delays.
//!
//! LCD_CLK is one clock on its net, and a data line changes only from one pixel
//! to another that differs, so a picture costs what is in it.
//!
//! # Where the manual leaves something open
//!
//! - LCD_CLK runs while LTDCEN is set, from the second edge of the kernel clock
//!   after the write on.
//! - The outputs change at the rising edge of LCD_CLK with PCPOL set, as the
//!   datasheet's figure 52 has it, and at the falling one otherwise.
//! - The data lines have a level nobody knows while DE is inactive.
//! - The window, the pixel format, the frame buffer and LEN of a layer hold for
//!   a whole frame, and are taken at its first pixel. The other registers hold
//!   from a reload on.
//! - LIF is set at the first pixel of a line. RRIF is set by a reload in the
//!   vertical blanking period alone.
//! - A pixel that the FIFO lacks sets FUIF and has a level nobody knows, and
//!   those after it are where they belong.
//! - Blending rounds down, as the DMA2D does.
//! - With a CLUT, the colour key is compared with its colours, as the manual's
//!   example has it, and not with what is before it, as its text does.
//! - A line of a frame buffer that does not begin with a word is fetched whole.
//! - A fetch takes no time but what the memory takes.
// TODO: measure these on hardware.
//!
//! Not modelled, and a fault: dithering, whose pseudo-random sequence no
//! document gives, a change of the timings or polarities with LTDCEN set, a
//! write to a CLUT while its layer is shown outside the vertical blanking
//! period, a layer that leaves the active area, Stop mode with LTDCEN set,
//! accesses that are not of a word, and reserved bits. The stall of the bus
//! while a register is accessed (section 43.3.3) is not modelled either.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use crate::gate::{Gate, Hold};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod layer;
mod lines;
mod scan;

use layer::Layer;
use lines::Lines;
pub use lines::SIGNALS;

/// The signal `ltdc_li`, which is LIF: table 428.
pub(crate) const LINE_TRIGGER: &str = "LTDC_LI";

pub mod reg {
    pub const SSCR: u32 = 0x08;
    pub const BPCR: u32 = 0x0C;
    pub const AWCR: u32 = 0x10;
    pub const TWCR: u32 = 0x14;
    pub const GCR: u32 = 0x18;
    pub const SRCR: u32 = 0x24;
    pub const BCCR: u32 = 0x2C;
    pub const IER: u32 = 0x34;
    pub const ISR: u32 = 0x38;
    pub const ICR: u32 = 0x3C;
    pub const LIPCR: u32 = 0x40;
    pub const CPSR: u32 = 0x44;
    pub const CDSR: u32 = 0x48;
    /// LTDC_L1CR. Those of layer 2 are [`LAYER`] after those of layer 1.
    pub const L1CR: u32 = 0x84;
    pub const LAYER: u32 = 0x80;
    /// The end of the registers of layer 2.
    pub const END: u32 = L1CR + 2 * LAYER;
}

// LTDC_GCR, section 43.7.5.
pub const HSPOL: u32 = 1 << 31;
pub const VSPOL: u32 = 1 << 30;
pub const DEPOL: u32 = 1 << 29;
pub const PCPOL: u32 = 1 << 28;
pub const DEN: u32 = 1 << 16;
pub const LTDCEN: u32 = 1 << 0;
const POLARITIES: u32 = HSPOL | VSPOL | DEPOL | PCPOL;
/// DRW, DGW and DBW, which "return" how many bits dithering has.
const WIDTHS: u32 = 0x2220;

// LTDC_SRCR, section 43.7.6.
pub const IMR: u32 = 1 << 0;
pub const VBR: u32 = 1 << 1;

// LTDC_IER, LTDC_ISR and LTDC_ICR, sections 43.7.8 to 43.7.10.
pub const LINE: u32 = 1 << 0;
pub const UNDERRUN: u32 = 1 << 1;
pub const TRANSFER_ERROR: u32 = 1 << 2;
pub const RELOAD: u32 = 1 << 3;
const FLAGS: u32 = 0b1111;

/// LTDC_CDSR after a reset, section 43.7.13.
const CDSR_RESET: u32 = 0xF;

/// The bits of the registers with a position in each half.
const POSITIONS: u32 = 0x0FFF_07FF;

const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(reset) }
}

/// The registers of the model, with the reset values of section 43.7.
pub const REGISTERS: &[ModelledRegister] = &[
    register("SSCR", reg::SSCR, 0),
    register("BPCR", reg::BPCR, 0),
    register("AWCR", reg::AWCR, 0),
    register("TWCR", reg::TWCR, 0),
    register("GCR", reg::GCR, WIDTHS),
    register("SRCR", reg::SRCR, 0),
    register("BCCR", reg::BCCR, 0),
    register("IER", reg::IER, 0),
    register("ISR", reg::ISR, 0),
    register("ICR", reg::ICR, 0),
    register("LIPCR", reg::LIPCR, 0),
    register("CPSR", reg::CPSR, 0),
    register("CDSR", reg::CDSR, CDSR_RESET),
    register("L1CR", 0x84, 0),
    register("L1WHPCR", 0x88, 0),
    register("L1WVPCR", 0x8C, 0),
    register("L1CKCR", 0x90, 0),
    register("L1PFCR", 0x94, 0),
    register("L1CACR", 0x98, 0xFF),
    register("L1DCCR", 0x9C, 0),
    register("L1BFCR", 0xA0, 0x607),
    register("L1CFBAR", 0xAC, 0),
    register("L1CFBLR", 0xB0, 0),
    register("L1CFBLNR", 0xB4, 0),
    register("L1CLUTWR", 0xC4, 0),
    register("L2CR", 0x104, 0),
    register("L2WHPCR", 0x108, 0),
    register("L2WVPCR", 0x10C, 0),
    register("L2CKCR", 0x110, 0),
    register("L2PFCR", 0x114, 0),
    register("L2CACR", 0x118, 0xFF),
    register("L2DCCR", 0x11C, 0),
    register("L2BFCR", 0x120, 0x607),
    register("L2CFBAR", 0x12C, 0),
    register("L2CFBLR", 0x130, 0),
    register("L2CFBLNR", 0x134, 0),
    register("L2CLUTWR", 0x144, 0),
];

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// Add the LTDC.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[global, error] = description.interrupts.as_slice() else {
        panic!("the LTDC has two interrupts")
    };
    let trigger = cx.signal(LINE_TRIGGER);
    let trigger = cx.sim.driver_add(trigger, Electrical::PLACEHOLDER);
    let now = cx.sim.now();
    cx.sim.nets_mut().drive(trigger, Drive::Low, now);
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        told: Hold::Idle,
        irqs: [global, error],
        lines: Lines::add(name, cx),
        timings: Timings::default(),
        gcr: 0,
        reloads: false,
        bccr: 0,
        ier: 0,
        isr: 0,
        lipcr: 0,
        running_since: None,
        has_run: false,
        layers: [Layer::new(), Layer::new()],
        frames: 0,
        losses: 0,
        trigger,
        triggers: false,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, scan::behaviour));
}

/// LTDC_SSCR, LTDC_BPCR, LTDC_AWCR and LTDC_TWCR: sections 43.4.1 and 43.7.1 to
/// 43.7.4.
#[derive(Clone, Copy, Debug, Default)]
struct Timings([u32; 4]);

/// The pixel in a line, and the line in a frame.
type Position = (u32, u32);

impl Timings {
    fn of(&self, index: usize) -> Position {
        (self.0[index] >> 16, self.0[index] & 0xFFFF)
    }

    /// The last pixel and line of the synchronisation.
    fn sync(&self) -> Position {
        self.of(0)
    }

    /// The last before the active area.
    fn back_porch(&self) -> Position {
        self.of(1)
    }

    /// The last of the active area.
    fn active(&self) -> Position {
        self.of(2)
    }

    /// The last of all.
    fn total(&self) -> Position {
        self.of(3)
    }

    /// Where the LTDC is at `cycle` cycles of LCD_CLK since it began.
    fn position(&self, cycles: u64) -> Position {
        let (width, height) = (u64::from(self.total().0) + 1, u64::from(self.total().1) + 1);
        let (line, x) = (cycles / width, cycles % width);
        (x as u32, (line % height) as u32)
    }

    fn is_active(&self, (x, y): Position) -> [bool; 2] {
        let (porch, active) = (self.back_porch(), self.active());
        [x > porch.0 && x <= active.0, y > porch.1 && y <= active.1]
    }

    fn is_sync(&self, (x, y): Position) -> [bool; 2] {
        [x <= self.sync().0, y <= self.sync().1]
    }

    /// The first line after the active area.
    fn blanking(&self) -> u32 {
        (self.active().1 + 1) % (self.total().1 + 1)
    }

    fn check(&self) -> Result<(), PeripheralFault> {
        let [x, y]: [[u32; 4]; 2] = [
            [0, 1, 2, 3].map(|index| self.of(index).0),
            [0, 1, 2, 3].map(|index| self.of(index).1),
        ];
        if !x.is_sorted() || !y.is_sorted() || x[1] == x[2] || y[1] == y[2] {
            return undefined("timings of the LTDC that do not add up, with LTDCEN set");
        }
        Ok(())
    }
}

/// The LTDC's registers.
#[derive(Clone)]
struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was told last.
    told: Hold,
    /// Of the global interrupt and of that for errors.
    irqs: [u32; 2],
    lines: Lines,
    timings: Timings,
    gcr: u32,
    /// VBR in LTDC_SRCR.
    reloads: bool,
    bccr: u32,
    ier: u32,
    isr: u32,
    lipcr: u32,
    /// The cycle of the first pixel of the first frame, while it runs.
    running_since: Option<u64>,
    /// It has run since the reset.
    has_run: bool,
    layers: [Layer; 2],
    /// How many frames have begun, so that a burst knows which it is for.
    frames: u64,
    /// `ltdc_ram_losses` of [`State`](crate::u5::State) as it saw it last.
    losses: u32,
    /// [`LINE_TRIGGER`], and whether it is high.
    trigger: DriverId,
    triggers: bool,
}

impl Regs {
    fn is_enabled(&self) -> bool {
        self.gcr & LTDCEN != 0
    }

    fn position(&self, cycle: u64) -> Position {
        match self.running_since {
            Some(since) if cycle >= since => self.timings.position(cycle - since),
            // "the timing generator block is reset to X = total width - 1, Y =
            // total height - 1".
            _ => self.timings.total(),
        }
    }

    fn cdsr(&self, cycle: u64) -> u32 {
        if !self.has_run {
            return CDSR_RESET;
        }
        let position = self.position(cycle);
        let ([hsync, vsync], [hde, vde]) =
            (self.timings.is_sync(position), self.timings.is_active(position));
        [vde, hde, vsync, hsync]
            .into_iter()
            .zip(0..)
            .map(|(is_on, bit)| u32::from(is_on) << bit)
            .sum()
    }

    /// Have the LTDC use what was written to the registers of the layers.
    fn reload(&mut self) {
        for layer in &mut self.layers {
            layer.active = layer.shadow;
        }
    }

    /// Lose the CLUTs if a Stop mode switched their memory off since.
    fn settle(&mut self, cx: &BusCx) {
        let losses = cx.shared::<Shared>().u5.ltdc_ram_losses;
        if std::mem::replace(&mut self.losses, losses) != losses {
            self.layers.iter_mut().for_each(Layer::clut_lose);
        }
    }

    /// Have [`LINE_TRIGGER`] follow LIF. Returns what to drive it to, if it
    /// changes.
    fn trigger(&mut self) -> Option<(DriverId, Drive)> {
        let triggers = self.isr & LINE != 0;
        let changes = std::mem::replace(&mut self.triggers, triggers) != triggers;
        changes.then_some((self.trigger, if triggers { Drive::High } else { Drive::Low }))
    }

    /// Tell the gate whether it is at work.
    fn note(&mut self, cx: &mut BusCx) {
        let what = "stopping the clock of the LTDC with LTDCEN set";
        let is_on = self.is_enabled() || self.running_since.is_some();
        let hold = if is_on { Hold::Unstoppable(what) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    fn check(&mut self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the LTDC with its clock disabled in RCC");
        }
        self.settle(cx);
        match size {
            Size::Word => Ok(()),
            _ => undefined("an access to a register of the LTDC that is not of a word"),
        }
    }

    fn gcr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(POLARITIES | WIDTHS | DEN | LTDCEN) != 0 {
            return undefined(RESERVED);
        }
        if value & DEN != 0 {
            return refused(
                "the dithering of the LTDC (LTDC_GCR DEN), whose pseudo-random sequence no \
                 document gives",
            );
        }
        if self.is_enabled() && (self.gcr ^ value) & POLARITIES != 0 {
            return refused("a change of a polarity of the LTDC with LTDCEN set");
        }
        if value & LTDCEN != 0 {
            self.timings.check()?;
        }
        self.gcr = value & (POLARITIES | LTDCEN);
        Ok(())
    }

    fn srcr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(IMR | VBR) != 0 {
            return undefined(RESERVED);
        }
        if value & IMR != 0 {
            self.reload();
        }
        // VBR "cannot be cleared through register write once it is set".
        self.reloads |= value & VBR != 0;
        Ok(())
    }

    /// The layer and the register of it that `offset` is in.
    fn layer_at(offset: u32) -> Option<(usize, usize)> {
        let offset = offset.checked_sub(reg::L1CR)?;
        let (layer, index) = (offset / reg::LAYER, offset % reg::LAYER / 4);
        let index = index as usize;
        (layer < 2 && layer::bits(index).is_some()).then_some((layer as usize, index))
    }

    fn layer_write(
        &mut self,
        (number, index): (usize, usize),
        value: u32,
        cycle: u64,
    ) -> Result<(), PeripheralFault> {
        if value & !layer::bits(index).unwrap_or(0) != 0 {
            return undefined(RESERVED);
        }
        let is_scanning = self.timings.is_active(self.position(cycle))[1];
        let layer = &mut self.layers[number];
        match index {
            // "must be configured only during blanking period or if the layer
            // is disabled".
            layer::reg::CLUTWR if layer.is_shown() && is_scanning => {
                return undefined(
                    "a write to a CLUT of the LTDC while its layer is shown (LTDC_LxCLUTWR)",
                );
            }
            layer::reg::CLUTWR => layer.clut_set(value),
            layer::reg::BFCR => {
                Layer::factors_check(value)?;
                layer.shadow[index] = value;
            }
            _ => layer.shadow[index] = value,
        }
        Ok(())
    }
}

const RESERVED: &str = "setting a reserved bit in a register of the LTDC";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        Ok(match offset {
            reg::SSCR..=reg::TWCR => self.timings.0[(offset - reg::SSCR) as usize / 4],
            reg::GCR => self.gcr | WIDTHS,
            reg::SRCR => u32::from(self.reloads) * VBR,
            reg::BCCR => self.bccr,
            reg::IER => self.ier,
            reg::ISR => self.isr,
            // Write-only.
            reg::ICR => 0,
            reg::LIPCR => self.lipcr,
            reg::CPSR => {
                let (x, y) = self.position(cx.cycle);
                x << 16 | y
            }
            reg::CDSR => self.cdsr(cx.cycle),
            _ => match Regs::layer_at(offset) {
                // Write-only.
                Some((_, layer::reg::CLUTWR)) => 0,
                // "Reading from the shadow registers returns the actual active
                // value."
                Some((layer, index)) => self.layers[layer].active[index],
                None => return Err(self.names.no_model(offset)),
            },
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        self.check(size, cx)?;
        let offset = addr - self.base;
        match offset {
            reg::SSCR..=reg::TWCR if value & !POSITIONS != 0 => return undefined(RESERVED),
            reg::SSCR..=reg::TWCR if self.is_enabled() => {
                return refused("a change of the timings of the LTDC with LTDCEN set");
            }
            reg::SSCR..=reg::TWCR => self.timings.0[(offset - reg::SSCR) as usize / 4] = value,
            reg::GCR => self.gcr_write(value)?,
            reg::SRCR => self.srcr_write(value)?,
            reg::BCCR if value >> 24 != 0 => return undefined(RESERVED),
            reg::BCCR => self.bccr = value,
            reg::IER | reg::ICR if value & !FLAGS != 0 => return undefined(RESERVED),
            reg::IER => self.ier = value,
            reg::ICR => self.isr &= !value,
            reg::LIPCR if value & !0x7FF != 0 => return undefined(RESERVED),
            reg::LIPCR => self.lipcr = value,
            // Read-only.
            reg::ISR | reg::CPSR | reg::CDSR => {}
            _ => match Regs::layer_at(offset) {
                Some(at) => self.layer_write(at, value, cx.cycle)?,
                None => return Err(self.names.no_model(offset)),
            },
        }
        if let Some((driver, drive)) = self.trigger() {
            cx.drive(driver, drive);
        }
        self.note(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// Figure 411.
    fn interrupts(&self, _: u64) -> u64 {
        let raised = self.isr & self.ier;
        let [global, error] = self.irqs;
        u64::from(raised & (LINE | RELOAD) != 0) << global
            | u64::from(raised & (UNDERRUN | TRANSFER_ERROR) != 0) << error
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.told != Hold::Idle {
            return refused("Stop mode with LTDCEN set");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        self.losses = cx.shared::<Shared>().u5.ltdc_ram_losses;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
