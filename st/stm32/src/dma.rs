//! The DMA controller, as on the STM32C0: RM0490 rev 6 chapter 11. A bus
//! master with three channels, each of which moves a block of data, one item
//! at a time, between two addresses.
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
//! request the channel's interrupt where DMA_CCRx enables them. Channel 1 has
//! an interrupt of its own, and channels 2 and 3 share one. A read or write
//! that nothing answers is a transfer error, which disables the channel
//! (section 11.4.7). After the last item a channel stays enabled and serves
//! nothing more, as DMA_CNDTRx is 0. In circular mode DMA_CNDTRx and the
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
//! Only memory-to-memory transfers (MEM2MEM) run, as no peripheral makes DMA
//! requests yet: each refuses its DMA enable. A channel that waits for
//! requests waits for ever.
//!
//! Not modelled, and a fault: a transfer to or from a peripheral's
//! registers, and a channel disabled while it transfers, or enabled again
//! without a new DMA_CNDTRx after it was stopped (section 11.4.5 rules out
//! that resumption). So is a change of DMA_CCRx other than its interrupt
//! enables and EN while EN is set, of DMA_CNDTRx, DMA_CPARx or DMA_CMARx
//! while it is set, MEM2MEM with CIRC, the reserved sizes, byte and halfword
//! accesses, which section 11.6 rules out, and accesses with the clock
//! disabled in RCC. The CPU and the DMA do not wait for each other on the
//! bus, as they would when both use the same memory (AN2548 rev 9 section
//! 5.3).

use microsim_core::Fault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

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

/// The registers of the DMA of a C011 or C031, with the reset values of
/// section 11.6.
pub const REGISTERS: &[ModelledRegister] = &[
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
];

pub type Dma = Async<Regs>;

/// Add the DMA. Its description has to give it three channels and two
/// interrupts, the first channel 1's and the second that of channels 2 and 3.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let channels = (1..).take_while(|x| description.register(&format!("CCR{x}")).is_some());
    let (3, &[one, two_three]) = (channels.count(), description.interrupts.as_slice()) else {
        panic!("a DMA has a model with three channels and two interrupts only")
    };
    let regs = Regs::new(description, chip, cx.gate(&description.name), [one, two_three]);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Serve the channels, one item at a time, and wait for a write while none
/// is active.
async fn behaviour(cx: Cx<Regs>) {
    // The cycle at which a masked arbitration's read comes: see the module's
    // documentation.
    let mut masked: Option<u64> = None;
    loop {
        let (x, read_at) = match masked.take() {
            Some(read_at) => {
                let x = cx.regs(|regs| regs.arbitrate()).expect("a masked arbitration has a pick");
                (x, read_at)
            }
            None => match cx.regs(|regs| regs.arbitrate()) {
                Some(x) => (x, cx.now() + ARBITRATION),
                None => {
                    cx.written().await;
                    continue;
                }
            },
        };
        let read = cx.regs(|regs| regs.channels[x].source());
        cx.until(read_at).await;
        if let Err(what) = cx.regs(|regs| regs.check_reach(read.0)) {
            cx.access(|regs, bus| bus.fault(regs.names.name(Fault::Unmodelled { what })));
            return;
        }
        let value = match cx.bus_read(read.0, read.1).await {
            Ok(value) => value,
            Err(_) => {
                cx.access(|regs, bus| regs.transfer_error(x, bus.cycle));
                cx.until(read_at + 1).await;
                continue;
            }
        };
        let write_at = read_at + READ;
        cx.until(write_at).await;
        let write = cx.regs(|regs| regs.channels[x].destination());
        if let Err(what) = cx.regs(|regs| regs.check_reach(write.0)) {
            cx.access(|regs, bus| bus.fault(regs.names.name(Fault::Unmodelled { what })));
            return;
        }
        if cx.bus_write(write.0, write.1, value).await.is_err() {
            cx.access(|regs, bus| regs.transfer_error(x, bus.cycle));
            cx.until(write_at + 1).await;
            continue;
        }
        // AN2548 rev 9 section 5.2: "When more than one channel is
        // requesting a DMA transfer, the DMA request arbitration can be
        // performed meanwhile the two last cycles of when the AHB bus is
        // accessed by the DMA."
        let requesting = cx.access(|regs, bus| regs.transferred(x, bus.cycle));
        if requesting > 1 {
            masked = Some(write_at + 1);
        } else {
            cx.until(write_at + 1).await;
        }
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
}

impl Channel {
    fn enabled(&self) -> bool {
        self.ccr & EN != 0
    }

    /// Whether the arbiter would serve it: an enabled channel with items left
    /// that starts on its own.
    fn requesting(&self) -> bool {
        self.enabled() && self.ndt != 0 && self.ccr & MEM2MEM != 0
    }

    fn priority(&self) -> u32 {
        (self.ccr & PL) >> 12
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

    fn raise(&mut self, flag: u32, cycle: u64) {
        self.flags |= flag;
        self.raised_at[flag.trailing_zeros() as usize] = cycle;
    }

    /// Whether an enabled flag has requested the interrupt by `cycle`: from
    /// the cycle after it rose.
    fn interrupt(&self, cycle: u64) -> bool {
        [(TCIF, TCIE), (HTIF, HTIE), (TEIF, TEIE)].into_iter().any(|(flag, enable)| {
            self.flags & flag != 0
                && self.ccr & enable != 0
                && self.raised_at[flag.trailing_zeros() as usize] < cycle
        })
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
    /// The interrupts of channel 1, and of channels 2 and 3.
    irqs: [u32; 2],
    channels: Vec<Channel>,
    /// The channel whose item was the last, if it is a memory-to-memory
    /// transfer.
    after_memory: Option<usize>,
    /// The address ranges of the chip's peripherals, first and last.
    peripherals: Vec<(u32, u32)>,
}

impl Regs {
    fn new(
        description: &PeripheralDescription,
        chip: &Description,
        gate: Gate,
        irqs: [u32; 2],
    ) -> Self {
        let peripherals = chip.peripherals.iter();
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            irqs,
            channels: vec![Channel::default(); 3],
            after_memory: None,
            peripherals: peripherals.map(|p| (p.base, p.base + (p.size - 1))).collect(),
        }
    }

    /// The channel to serve next: the requesting one with the highest PL,
    /// and of those the lowest number. After an item of a memory-to-memory
    /// transfer, another channel if one requests (section 11.4.4).
    fn arbitrate(&self) -> Option<usize> {
        let best = |passed: Option<usize>| {
            let channels = self.channels.iter().enumerate();
            let requesting = channels.filter(|&(x, c)| c.requesting() && Some(x) != passed);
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

    /// Refuse an address in a peripheral's registers.
    fn check_reach(&self, addr: u32) -> Result<(), &'static str> {
        if self.peripherals.iter().any(|&(first, last)| (first..=last).contains(&addr)) {
            return Err("a DMA transfer to or from a peripheral's registers");
        }
        Ok(())
    }

    /// Channel `x` has written its item at `cycle`: count it, raise the
    /// flags it earns, and start again in circular mode. Returns how many
    /// channels request now.
    fn transferred(&mut self, x: usize, cycle: u64) -> usize {
        let channel = &mut self.channels[x];
        self.after_memory = (channel.ccr & MEM2MEM != 0).then_some(x);
        let (psize, msize) = channel.sizes();
        if channel.ccr & PINC != 0 {
            channel.pa = channel.pa.wrapping_add(psize.bytes());
        }
        if channel.ccr & MINC != 0 {
            channel.ma = channel.ma.wrapping_add(msize.bytes());
        }
        channel.ndt -= 1;
        let done = channel.programmed - channel.ndt;
        // The model's choice for an odd number: see the module's
        // documentation.
        if done * 2 >= channel.programmed && (done - 1) * 2 < channel.programmed {
            channel.raise(HTIF, cycle);
        }
        if channel.ndt == 0 {
            channel.raise(TCIF, cycle);
            // Section 11.4.5: "In circular mode, after the last data
            // transfer, the DMA_CNDTRx register is automatically reloaded".
            if channel.ccr & CIRC != 0 {
                channel.ndt = channel.programmed;
                channel.restart();
            }
        }
        self.channels.iter().filter(|channel| channel.requesting()).count()
    }

    /// Channel `x`'s read or write found nothing at `cycle`: the channel
    /// is disabled and TEIF rises (section 11.4.7).
    fn transfer_error(&mut self, x: usize, cycle: u64) {
        self.after_memory = None;
        let channel = &mut self.channels[x];
        channel.ccr &= !EN;
        channel.raise(TEIF, cycle);
    }

    // ---- registers ----

    fn isr(&self) -> u32 {
        let flags = self.channels.iter().map(|channel| {
            let global = if channel.flags != 0 { GIF } else { 0 };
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
        (x < self.channels.len() && register <= reg::CMAR).then_some((x, register))
    }

    fn register(&self, offset: u32) -> Result<u32, Fault> {
        if let Some((x, register)) = self.channel_register(offset) {
            let channel = &self.channels[x];
            return Ok(match register {
                reg::CCR => channel.ccr,
                reg::CNDTR => channel.ndt,
                reg::CPAR => channel.cpar,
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

    fn write_ifcr(&mut self, value: u32) -> Result<(), Fault> {
        let bits = (1 << (4 * self.channels.len())) - 1;
        if value & !bits != 0 {
            return Err(Fault::Unmodelled {
                what: "a bit of DMA_IFCR that is reserved, or for a channel the chip does not have",
            });
        }
        for (x, channel) in self.channels.iter_mut().enumerate() {
            let clear = value >> (4 * x) & 0b1111;
            // Section 11.6.2: CGIFx clears every flag of the channel. GIFx is
            // the others' OR, so it clears with the last of them.
            channel.flags &= if clear & GIF != 0 { 0 } else { !clear };
        }
        Ok(())
    }

    fn write_ccr(&mut self, x: usize, value: u32) -> Result<(), Fault> {
        if value & !0x7FFF != 0 {
            return Err(Fault::Unmodelled { what: "a reserved bit of DMA_CCRx" });
        }
        let channel = &self.channels[x];
        let old = channel.ccr;
        if old & EN != 0 && (old ^ value) & !WHILE_ENABLED != 0 {
            // Section 11.6.3: the fields "must not be written when the channel
            // is enabled".
            return Err(Fault::Unmodelled {
                what: "a change of DMA_CCRx other than of TCIE, HTIE, TEIE or EN while EN is set",
            });
        }
        if value & PSIZE == PSIZE || value & MSIZE == MSIZE {
            return Err(Fault::Unmodelled { what: "a reserved size (11) in DMA_CCRx" });
        }
        let mut value = value;
        if channel.flags & TEIF != 0 {
            // Section 11.4.7: EN "cannot be set again by software … until the
            // TEIFx bit of the DMA_ISR register is cleared". A transfer error
            // cleared it.
            value &= !EN;
        }
        let enabling = old & EN == 0 && value & EN != 0;
        if enabling {
            if value & (MEM2MEM | CIRC) == MEM2MEM | CIRC {
                // Section 11.4.5: "The memory-to-memory mode must not be used
                // in circular mode."
                return Err(Fault::Unmodelled {
                    what: "a DMA channel enabled with both MEM2MEM and CIRC",
                });
            }
            if channel.stopped {
                return Err(Fault::Unmodelled {
                    what: "a DMA channel enabled again without a new DMA_CNDTRx after it was \
                           stopped, which RM0490 rev 6 section 11.4.5 does not support",
                });
            }
        }
        let disabling = old & EN != 0 && value & EN == 0;
        // A memory-to-memory channel transfers until its last item.
        if disabling && channel.requesting() {
            return Err(Fault::Unmodelled { what: "a DMA channel disabled while it transfers" });
        }
        let channel = &mut self.channels[x];
        if disabling && channel.ndt != 0 {
            channel.stopped = true;
        }
        if enabling {
            channel.restart();
        }
        channel.ccr = value;
        Ok(())
    }

    fn write_register(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        let Some((x, register)) = self.channel_register(offset) else {
            return match offset {
                // Read-only.
                reg::ISR => Ok(()),
                reg::IFCR => self.write_ifcr(value),
                offset => Err(self.names.no_model(offset)),
            };
        };
        if register == reg::CCR {
            return self.write_ccr(x, value);
        }
        let channel = &mut self.channels[x];
        let old = match register {
            reg::CNDTR => channel.ndt,
            reg::CPAR => channel.cpar,
            _ => channel.cmar,
        };
        if channel.enabled() {
            if value != old {
                // Sections 11.6.4 to 11.6.6: "It must not be written when the
                // channel is enabled".
                return Err(Fault::Unmodelled {
                    what: "a change of DMA_CNDTRx, DMA_CPARx or DMA_CMARx while EN is set",
                });
            }
            return Ok(());
        }
        match register {
            reg::CNDTR => {
                if value > 0xFFFF {
                    return Err(Fault::Unmodelled { what: "a reserved bit of DMA_CNDTRx" });
                }
                channel.ndt = value;
                channel.programmed = value;
                channel.stopped = false;
            }
            reg::CPAR => channel.cpar = value,
            _ => channel.cmar = value,
        }
        Ok(())
    }

    fn check_access(&self, size: Size, cx: &mut BusCx) -> Result<(), Fault> {
        if !self.gate.is_on(cx) {
            return Err(Fault::Unmodelled { what: "a DMA with its clock disabled in RCC" });
        }
        if size != Size::Word {
            // Section 11.6: "The DMA registers have to be accessed by words
            // (32-bit)."
            return Err(Fault::Unmodelled { what: "a byte or halfword access to a DMA register" });
        }
        Ok(())
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let [one, two_three] = self.irqs;
        let line = |channels: &[Channel], irq: u32| {
            if channels.iter().any(|channel| channel.interrupt(cycle)) { 1 << irq } else { 0 }
        };
        line(&self.channels[..1], one) | line(&self.channels[1..], two_three)
    }
}

impl Registers for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        let value = self.check_access(size, cx).and_then(|()| self.register(addr - self.base));
        value.map_err(|fault| self.names.name(fault))
    }

    /// While a channel is enabled, RCC keeps the clock on. A transfer error
    /// that disables the last one lets it go at the next write.
    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        let written = self.check_access(size, cx);
        let written = written.and_then(|()| self.write_register(addr - self.base, value));
        written.map_err(|fault| self.names.name(fault))?;
        let running = self.channels.iter().any(Channel::enabled);
        cx.shared_mut::<Shared>().gates.hold(self.gate, running);
        Ok(())
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }
}

#[cfg(test)]
mod tests;
