//! EXTI, the extended interrupt and event controller, as on the STM32C0: RM0490
//! rev 6 section 14. Its 16 configurable lines turn edges on GPIO pins into
//! interrupts.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function wakes when the pin of a line that
//! can raise an interrupt changes.
//!
//! Each line selects a pin from a port in EXTI_EXTICRx (section 14.5.11), and
//! sees that pin's input, which analog mode switches off (section 8.3.12).
//! A floating or unknown input reads as low, and is a finding. An edge that
//! EXTI_RTSR1 or EXTI_FTSR1 selects sets the line's rising or falling
//! pending bit, but only while EXTI_IMR1 unmasks the line (section 14.3.1:
//! "The pending register is only set for an unmasked interrupt"). Setting a
//! bit of EXTI_SWIER1 is a rising edge on its line, whatever RTSR1 says
//! (section 14.4). Writing 1 to a pending bit clears it.
//!
//! An edge sets the pending bit at the first HCLK edge after it, and a
//! pending bit requests the interrupt from the edge after that. Lines 0 and
//! 1 share the interrupt EXTI0_1, lines 2 and 3 EXTI2_3, and lines 4 to 15
//! EXTI4_15 (table 56).
// TODO: measure on hardware: how many HCLK cycles the edge detection and
// synchronisation take; whether an edge reaches EXTI when its pin leaves
// analog mode, or when EXTI_EXTICRx moves a line to a pin at another level
// (the model: no); whether a pending bit still requests the interrupt after
// its line is masked again (the model: it does, as the mask comes before the
// pending register in figure 26).
//!
//! Not modelled, and a fault when selected: CPU events (EXTI_EMR1), lines on a
//! port the chip does not have, on a reserved port value, or on a pin that the
//! option bytes make something else. A SYSCFG remap that moves the GPIO of a
//! line that can set its pending bit to another pin is a fault too (see
//! [`crate::syscfg`]): neither document says whether the move is an edge.
//!
//! A line that EXTI_IMR1 unmasks wakes the chip from Stop mode with its
//! interrupt (see [`crate::pwr`]). The direct line 19 is the RTC's, which
//! checks its mask. The masks of the other direct lines are kept, but their
//! sources do not wake the chip in the model. Stop mode with a pending bit
//! set whose interrupt does not wake the core is a fault: the chip aborts
//! the entry then, whatever the NVIC has enabled (RM0490 rev 6 table 28,
//! note 2).

use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::first;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, PortInputs, Shared,
    syscfg,
};

pub mod reg {
    pub const RTSR1: u32 = 0x00;
    pub const FTSR1: u32 = 0x04;
    pub const SWIER1: u32 = 0x08;
    pub const RPR1: u32 = 0x0C;
    pub const FPR1: u32 = 0x10;
    pub const EXTICR1: u32 = 0x60;
    pub const EXTICR4: u32 = 0x6C;
    pub const IMR1: u32 = 0x80;
    pub const EMR1: u32 = 0x84;
}

/// The configurable lines, one bit each.
const LINES: u32 = 0xFFFF;

/// The bits of EXTI_IMR1: the configurable lines, and the direct lines 19,
/// 23, 25 and 31 (section 14.5.12).
const IMR_BITS: u32 = LINES | 1 << 19 | 1 << 23 | 1 << 25 | 1 << 31;

/// EXTI_IMR1's reset value, with the direct lines unmasked.
const IMR_RESET: u32 = 0xFFF8_0000;

/// The lines of each interrupt, in the order of the description's.
const GROUPS: [u32; 3] = [0b11, 0b1100, 0xFFF0];

/// Who reports an unclear input.
const BY: &str = "an EXTI line";

/// The registers of EXTI, with the reset values of section 14.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RTSR1", offset: reg::RTSR1, reset: Some(0) },
    ModelledRegister { name: "FTSR1", offset: reg::FTSR1, reset: Some(0) },
    ModelledRegister { name: "SWIER1", offset: reg::SWIER1, reset: Some(0) },
    ModelledRegister { name: "RPR1", offset: reg::RPR1, reset: Some(0) },
    ModelledRegister { name: "FPR1", offset: reg::FPR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR1", offset: reg::EXTICR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR2", offset: reg::EXTICR1 + 4, reset: Some(0) },
    ModelledRegister { name: "EXTICR3", offset: reg::EXTICR1 + 8, reset: Some(0) },
    ModelledRegister { name: "EXTICR4", offset: reg::EXTICR4, reset: Some(0) },
    ModelledRegister { name: "IMR1", offset: reg::IMR1, reset: Some(IMR_RESET) },
    ModelledRegister { name: "EMR1", offset: reg::EMR1, reset: Some(0) },
];

pub type Exti = Async<Regs>;

/// Add EXTI.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[a, b, c] = description.interrupts.as_slice() else { panic!("EXTI has three interrupts") };
    let remaps = syscfg::remaps(chip).iter().map(|remap| cx.signal(&remap.signal())).collect();
    let regs = Regs::new(description, [a, b, c], remaps);
    cx.shared.exti_lines = IMR_RESET;
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up, and again when a watched pin changes, when a pending bit's
/// request becomes visible, after a write, and when SYSCFG remaps a pin.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (watched, wake) = cx.access(|regs, bus| {
            regs.catch_up(bus);
            let mut watched = regs.watched(bus.shared::<Shared>());
            watched.extend(&regs.remaps);
            (watched, regs.next_wake(bus.cycle))
        });
        let changes = watched.into_iter().map(|net| cx.changed(net));
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle))).chain(changes))
            .await;
    }
}

/// The registers and the pending edges.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irqs: [u32; 3],
    rtsr: u32,
    ftsr: u32,
    rpr: u32,
    fpr: u32,
    exticr: [u32; 4],
    imr: u32,
    /// The pins' changes up to this time have been looked at.
    seen: Time,
    /// Edges found but not yet synchronised: the cycle at which each sets its
    /// pending bit, its line and whether it rose.
    arriving: Vec<(u64, usize, bool)>,
    /// The cycle at which each line last became pending.
    raised_at: [u64; 16],
    /// The nets of SYSCFG's remaps.
    remaps: Vec<NetId>,
    /// For each line that can set its pending bit, its port value and the
    /// net it was last caught up on.
    watching: [Option<(u32, NetId)>; 16],
}

impl Regs {
    fn new(description: &PeripheralDescription, irqs: [u32; 3], remaps: Vec<NetId>) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            irqs,
            rtsr: 0,
            ftsr: 0,
            rpr: 0,
            fpr: 0,
            exticr: [0; 4],
            imr: IMR_RESET,
            seen: Time::ZERO,
            arriving: Vec::new(),
            raised_at: [0; 16],
            remaps,
            watching: [None; 16],
        }
    }

    /// The lines that can set a pending bit: an edge selected and the
    /// interrupt unmasked.
    fn active(&self) -> u32 {
        (self.rtsr | self.ftsr) & self.imr & LINES
    }

    /// The port value that EXTI_EXTICRx gives `line`.
    fn port_value(&self, line: usize) -> u32 {
        self.exticr[line / 4] >> (8 * (line % 4)) & 0xFF
    }

    /// The port of `line`, and its inputs, if the chip has it.
    fn source<'a>(&self, line: usize, shared: &'a Shared) -> Option<&'a PortInputs> {
        // Section 14.5.11: 0x04 and above 0x05 are reserved, and checked on
        // writing.
        let letter = ['A', 'B', 'C', 'D', 'E', 'F'][self.port_value(line) as usize];
        shared.inputs.get(&letter)
    }

    /// The nets of the active lines' pins.
    fn watched(&self, shared: &Shared) -> Vec<NetId> {
        let active = self.active();
        (0..16)
            .filter(|line| active >> line & 1 != 0)
            .filter_map(|line| self.source(line, shared).map(|inputs| inputs.nets[line]))
            .collect()
    }

    /// Look at the active lines' pins up to `cx.cycle`, and set the pending
    /// bits that are due.
    fn catch_up(&mut self, cx: &mut BusCx) {
        let mut findings = Vec::new();
        let until = cx.clock.time_of_edge(cx.cycle);
        let active = self.active();
        let shared = cx.shared::<Shared>();
        let mut remapped = false;
        let watching = std::mem::take(&mut self.watching);
        for line in (0..16).filter(|line| active >> line & 1 != 0) {
            let Some(inputs) = self.source(line, shared) else { continue };
            let net = inputs.nets[line];
            let port = self.port_value(line);
            remapped |= watching[line].is_some_and(|was| was.0 == port && was.1 != net);
            self.watching[line] = Some((port, net));
            if inputs.analog >> line & 1 != 0 {
                continue;
            }
            let history = cx.nets.history(net);
            let start = history.partition_point(|&(time, _)| time <= self.seen);
            let mut high = history[start.saturating_sub(1)].1 == Level::High;
            for &(time, level) in history[start..].iter().take_while(|&&(time, _)| time <= until) {
                findings.extend(Finding::unclear_input(level, net, time, BY));
                let now_high = level == Level::High;
                let selected = if now_high { self.rtsr } else { self.ftsr };
                if now_high != high && selected >> line & 1 != 0 {
                    let at = cx.clock.edge_at_or_after(time + Time::from_ps(1));
                    self.arriving.push((at, line, now_high));
                }
                high = now_high;
            }
        }
        self.seen = until;
        for finding in findings {
            cx.report(finding);
        }
        if remapped {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a SYSCFG remap of a pin under an EXTI line that can set its pending bit",
            });
        }
        self.sync(cx.cycle);
    }

    /// Set the pending bits of the edges synchronised by `cycle`.
    fn sync(&mut self, cycle: u64) {
        let (due, later) = self.arriving.drain(..).partition(|&(at, ..)| at <= cycle);
        self.arriving = later;
        for (at, line, rising) in due {
            self.raise(line, rising, at);
        }
    }

    fn raise(&mut self, line: usize, rising: bool, cycle: u64) {
        if (self.rpr | self.fpr) >> line & 1 == 0 {
            self.raised_at[line] = cycle;
        }
        if rising {
            self.rpr |= 1 << line;
        } else {
            self.fpr |= 1 << line;
        }
    }

    /// The next cycle after `cycle` at which an edge sets its pending bit, or
    /// at which [`Regs::interrupts`] can change without an access.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let pending = self.rpr | self.fpr;
        let visible = (0..16)
            .filter(|line| pending >> line & 1 != 0 && self.raised_at[*line] >= cycle)
            .map(|line| self.raised_at[line] + 1);
        self.arriving.iter().map(|&(at, ..)| at).chain(visible).min()
    }

    /// Check that the active lines are on pins that exist, and report the
    /// newly active lines whose pin is unclear now.
    fn check_lines(&self, was_active: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let active = self.active();
        let shared = cx.shared::<Shared>();
        let mut findings = Vec::new();
        for line in (0..16).filter(|line| active >> line & 1 != 0) {
            let Some(inputs) = self.source(line, shared) else {
                return Err(PeripheralFault::Unmodelled {
                    what: "an EXTI line on a port the chip does not have",
                });
            };
            if let Some(taken) = inputs.reserved[line] {
                return Err(PeripheralFault::Unmodelled { what: taken.exti() });
            }
            if was_active >> line & 1 == 0 && inputs.analog >> line & 1 == 0 {
                let net = inputs.nets[line];
                let time = cx.clock.time_of_edge(cx.cycle);
                findings.extend(Finding::unclear_input(cx.nets.level(net), net, time, BY));
            }
        }
        for finding in findings {
            cx.report(finding);
        }
        Ok(())
    }

    // ---- registers ----

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::RTSR1 => self.rtsr,
            reg::FTSR1 => self.ftsr,
            // Section 14.5.3: "Reading of any bit always returns 0."
            reg::SWIER1 => 0,
            reg::RPR1 => self.rpr,
            reg::FPR1 => self.fpr,
            reg::EXTICR1..=reg::EXTICR4 if offset.is_multiple_of(4) => {
                self.exticr[((offset - reg::EXTICR1) / 4) as usize]
            }
            reg::IMR1 => self.imr,
            reg::EMR1 => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Write the bits under `mask` of the register at `offset`.
    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        mask: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value & mask;
        let reserved = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        let merge = |old: u32| old & !mask | value;
        let was_active = self.active();
        let old = (self.rtsr, self.ftsr, self.exticr, self.imr);
        match offset {
            reg::RTSR1 => {
                reserved(LINES, "a reserved bit of EXTI_RTSR1")?;
                self.rtsr = merge(self.rtsr);
            }
            reg::FTSR1 => {
                reserved(LINES, "a reserved bit of EXTI_FTSR1")?;
                self.ftsr = merge(self.ftsr);
            }
            reg::SWIER1 => {
                reserved(LINES, "a reserved bit of EXTI_SWIER1")?;
                // Section 14.4: a rising edge, "irrespective of the EXTI_RTSR1
                // register setting", which sets the pending bit only while the
                // line is unmasked (table 61).
                let triggered = value & self.imr;
                for line in (0..16).filter(|line| triggered >> line & 1 != 0) {
                    self.raise(line, true, cx.cycle);
                }
            }
            reg::RPR1 => {
                reserved(LINES, "a reserved bit of EXTI_RPR1")?;
                self.rpr &= !value;
            }
            reg::FPR1 => {
                reserved(LINES, "a reserved bit of EXTI_FPR1")?;
                self.fpr &= !value;
            }
            reg::EXTICR1..=reg::EXTICR4 if offset.is_multiple_of(4) => {
                // Section 14.5.11: 0x00 to 0x03 select ports A to D, 0x05
                // port F, and the rest are reserved.
                let bytes = (0..4).filter(|byte| mask >> (8 * byte) & 0xFF != 0);
                if bytes.map(|byte| value >> (8 * byte) & 0xFF).any(|port| port == 4 || port > 5) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved EXTI_EXTICRx port value",
                    });
                }
                let index = ((offset - reg::EXTICR1) / 4) as usize;
                self.exticr[index] = merge(self.exticr[index]);
            }
            reg::IMR1 => {
                // Section 14.5.12: the reserved bits "must be kept at reset
                // value", which is 1 for bits 20 to 22, 24 and 26 to 30.
                if (value ^ IMR_RESET) & mask & !IMR_BITS != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of EXTI_IMR1",
                    });
                }
                self.imr = merge(self.imr);
            }
            reg::EMR1 => {
                if value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "CPU events from EXTI (EXTI_EMR1)",
                    });
                }
            }
            offset => return Err(self.names.no_model(offset)),
        }
        if let Err(fault) = self.check_lines(was_active, cx) {
            (self.rtsr, self.ftsr, self.exticr, self.imr) = old;
            return Err(fault);
        }
        // Borrowing what is shared to change it has every peripheral polled.
        if self.imr != old.3 {
            cx.shared_mut::<Shared>().exti_lines = self.imr;
        }
        Ok(())
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requesting = self.requesting(cycle);
        GROUPS
            .iter()
            .zip(self.irqs)
            .filter(|&(&group, _)| requesting & group != 0)
            .fold(0, |requests, (_, irq)| requests | 1 << irq)
    }

    /// The lines whose pending bits request their interrupts at `cycle`.
    fn requesting(&self, cycle: u64) -> u32 {
        let pending = self.rpr | self.fpr;
        (0..16)
            .filter(|&line| pending >> line & 1 != 0 && self.raised_at[line] < cycle)
            .fold(0, |lines, line| lines | 1 << line)
    }

    /// The lines that request interrupt `line` at `cycle`, one bit each from
    /// the first of its group, as SYSCFG_ITLINE5 to 7 show them: EXTI0 and 1,
    /// EXTI2 and 3, and EXTI4 to 15 (RM0490 rev 6 sections 9.1.9 to 9.1.11).
    pub fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        let group = GROUPS.iter().zip(self.irqs).find(|&(_, irq)| irq == line);
        group.map_or(0, |(&group, _)| (self.requesting(cycle) & group) >> group.trailing_zeros())
    }
}

/// The bits of a word that an access of `size` covers, before the shift to
/// its offset.
fn size_mask(size: Size) -> u32 {
    match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    }
}

impl Regs {
    fn read_register(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        Ok(self.register(offset & !3)? >> shift & size_mask(size))
    }

    fn write_sized(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        self.write_register(offset & !3, value << shift, size_mask(size) << shift, cx)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.read_register(addr, size, cx)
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

/// Section 14.5: "All the registers can be accessed with word (32-bit),
/// half-word (16-bit) and byte (8-bit) access."
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        Regs::interrupt_sources(self, line, cycle)
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.rpr | self.fpr != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with a bit of EXTI_RPR1 or EXTI_FPR1 set, which aborts the entry",
            });
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
