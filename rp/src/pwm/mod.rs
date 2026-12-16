//! The PWM: RP2040 datasheet section 4.5.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Pwm`], and [`run`] wakes at the edges where an output
//! changes or a wrap needs to be seen. Each of the 16 outputs, A and B of
//! the eight slices, is a net inside the chip, which a pin with PWM as its
//! function follows (table 536).
//!
//! # What is modelled
//!
//! Free-running slices: the counter, the wrap value and the compare
//! values, with their double buffering, trailing-edge and phase-correct
//! modulation, the inversion of either output, the fractional clock
//! divider, CTR, the global EN and the wrap interrupt through INTR, INTE,
//! INTF and INTS.
//!
//! A fault: the B pin as an input (DIVMODE other than 0), phase advance and
//! retard (PH_ADV and PH_RET), a divisor with an INT of 0 and a FRAC, a
//! change of PH_CORRECT while the slice runs, and a counter above the wrap
//! value while it runs. The DREQs of the wraps have no model, and the DMA
//! refuses them.
//!
//! # Timing model
//!
//! The counter counts on edges of the system clock. Between two accesses
//! nothing changes its course, so the model works out where it is from
//! the number of edges since, and does not count them one by one.
//!
//! The divider is "a first-order delta-sigma type" (section 4.5.2.4). It
//! adds 16 to a sum at each edge, and the counter counts at each edge at
//! which the sum reaches the divisor, in 16ths, which the sum then loses.
//! A write of 1 to EN, or a write of DIV, starts the sum at 0, so that a
//! divisor of 1 counts at the first edge after the write.
//!
//! The counter counts from 0 to TOP and wraps to 0. In phase-correct mode
//! it counts from 0 up to TOP and back down to 0, with each end twice: the
//! copies of CC and TOP are taken "on the 0 to 0 count transition"
//! (section 4.5.2.3), and the period is "(TOP + 1) × (CSR_PH_CORRECT + 1)"
//! counts (section 4.5.2.6). An output is high while the counter is below
//! its compare value, unless it is inverted, and changes at the edge at
//! which the counter does.
// TODO: measure on hardware: the phase of the divider's sum after EN and
// DIV are written (the model: 0), whether an output changes at the edge
// the counter does or a cycle later, the counter's direction after a
// write of CTR in phase-correct mode (the model: as it was), and whether
// CC and TOP written while the slice is disabled take effect at once (the
// model: they do, as the example of section 4.5.2.1 writes them and then
// enables the slice).

#[cfg(test)]
mod tests;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::Sim;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, NetId};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};

/// The slices, each with outputs A and B.
const SLICES: usize = 8;
/// The outputs, A and B of each slice in turn.
const CHANNELS: usize = 2 * SLICES;

/// The registers of slice 0. Those of the others follow, 0x14 bytes apart
/// (table 537).
const CSR: u32 = 0x000;
const DIV: u32 = 0x004;
const CTR: u32 = 0x008;
const CC: u32 = 0x00C;
const TOP: u32 = 0x010;
const SLICE_REGISTERS: u32 = 0x014;
const EN: u32 = 0x0A0;
const INTR: u32 = 0x0A4;
const INTE: u32 = 0x0A8;
const INTF: u32 = 0x0AC;
const INTS: u32 = 0x0B0;

// CSR (table 538).
const CSR_EN: u32 = 1 << 0;
const PH_CORRECT: u32 = 1 << 1;
const A_INV: u32 = 1 << 2;
const DIVMODE: u32 = 3 << 4;
const PH_RET: u32 = 1 << 6;
const PH_ADV: u32 = 1 << 7;
/// The bits of CSR that hold a value: all but PH_ADV and PH_RET, which
/// clear themselves.
const CSR_BITS: u32 = 0x3F;

/// DIV (table 539): INT in bits 11 to 4, which resets to 1, and FRAC in
/// bits 3 to 0.
const DIV_BITS: u32 = 0xFFF;
const DIV_RESET: u32 = 0x010;
/// TOP resets to 0xffff (table 542).
const TOP_RESET: u32 = 0xFFFF;
/// A bit for each slice, in EN and the interrupt registers (tables 543 to
/// 547).
const SLICE_BITS: u32 = 0xFF;

/// The registers the model implements.
pub(crate) const REGISTERS: &[Modelled] = &{
    const NAMES: [[&str; 5]; SLICES] = [
        ["CH0_CSR", "CH0_DIV", "CH0_CTR", "CH0_CC", "CH0_TOP"],
        ["CH1_CSR", "CH1_DIV", "CH1_CTR", "CH1_CC", "CH1_TOP"],
        ["CH2_CSR", "CH2_DIV", "CH2_CTR", "CH2_CC", "CH2_TOP"],
        ["CH3_CSR", "CH3_DIV", "CH3_CTR", "CH3_CC", "CH3_TOP"],
        ["CH4_CSR", "CH4_DIV", "CH4_CTR", "CH4_CC", "CH4_TOP"],
        ["CH5_CSR", "CH5_DIV", "CH5_CTR", "CH5_CC", "CH5_TOP"],
        ["CH6_CSR", "CH6_DIV", "CH6_CTR", "CH6_CC", "CH6_TOP"],
        ["CH7_CSR", "CH7_DIV", "CH7_CTR", "CH7_CC", "CH7_TOP"],
    ];
    const RESETS: [u32; 5] = [0, DIV_RESET, 0, 0, TOP_RESET];
    const GLOBAL: [&str; 5] = ["EN", "INTR", "INTE", "INTF", "INTS"];
    let mut registers = [Modelled { name: "", offset: 0, reset: None }; 5 * SLICES + 5];
    let mut index = 0;
    while index < 5 * SLICES {
        let (slice, register) = (index / 5, index % 5);
        let offset = slice as u32 * SLICE_REGISTERS + 4 * register as u32;
        let reset = Some(RESETS[register]);
        registers[index] = Modelled { name: NAMES[slice][register], offset, reset };
        index += 1;
    }
    while index < registers.len() {
        let register = index - 5 * SLICES;
        let offset = EN + 4 * register as u32;
        registers[index] = Modelled { name: GLOBAL[register], offset, reset: Some(0) };
        index += 1;
    }
    registers
};

/// The outputs of the slices, nets inside the chip that the pads follow.
#[derive(Clone, Copy)]
pub(crate) struct Outputs {
    /// A and B of each slice in turn, with the PWM's drivers on them.
    nets: [(NetId, DriverId); CHANNELS],
}

impl Outputs {
    /// The outputs, low as after reset.
    pub(crate) fn new(sim: &mut Sim) -> Outputs {
        let nets = std::array::from_fn(|channel| {
            let name = format!("PWM{}_{}", channel / 2, ["A", "B"][channel % 2]);
            let net = sim.add_net(&name);
            let driver = sim.add_driver(net);
            sim.drive(driver, Drive::Low);
            (net, driver)
        });
        Outputs { nets }
    }

    /// The net of the output that GPIO `pin` has with PWM as its function.
    ///
    /// Table 536: GPIO0 to GPIO15 have A and B of slices 0 to 7 in turn,
    /// and GPIO16 to GPIO29 again from slice 0.
    pub(crate) fn of_gpio(&self, pin: usize) -> NetId {
        self.nets[pin % CHANNELS].0
    }

    /// Drive the outputs to `levels`, a bit each, high for 1.
    pub(crate) fn drive(&self, levels: u16, cx: &mut BusCx) {
        for (channel, &(_, driver)) in self.nets.iter().enumerate() {
            let drive = if levels >> channel & 1 != 0 { Drive::High } else { Drive::Low };
            if cx.nets.drive_of(driver) != drive {
                cx.drive(driver, drive);
            }
        }
    }
}

/// A slice.
#[derive(Clone, Copy)]
struct Slice {
    csr: u32,
    div: u32,
    /// The counter.
    ctr: u32,
    /// CC and TOP as software wrote them.
    cc: u32,
    top: u32,
    /// The copies of CC and TOP that the counter and the outputs work
    /// with, taken at each wrap, and at each write while the slice is
    /// disabled.
    latched_cc: u32,
    latched_top: u32,
    /// The counter counts down, in phase-correct mode.
    down: bool,
    /// The edge since which the divider counts, and the sum it had then,
    /// in 16ths of a count.
    from: u64,
    sum: u64,
    /// The edge of the wrap that set the slice's bit in INTR.
    wrapped_at: u64,
}

impl Slice {
    const RESET: Slice = Slice {
        csr: 0,
        div: DIV_RESET,
        ctr: 0,
        cc: 0,
        top: TOP_RESET,
        latched_cc: 0,
        latched_top: TOP_RESET,
        down: false,
        from: 0,
        sum: 0,
        wrapped_at: 0,
    };

    fn enabled(&self) -> bool {
        self.csr & CSR_EN != 0
    }

    fn phase_correct(&self) -> bool {
        self.csr & PH_CORRECT != 0
    }

    /// The divisor in 16ths: INT and FRAC, where an INT of 0 is 256
    /// (section 4.5.2.5: "At maximum division (writing 0 to DIV_INT)").
    fn divisor(&self) -> u64 {
        let int = match self.div >> 4 {
            0 => 256,
            int => u64::from(int),
        };
        16 * int + u64::from(self.div & 0xF)
    }

    /// The counts in a period of the latched TOP.
    fn period(&self) -> u64 {
        (u64::from(self.latched_top) + 1) * if self.phase_correct() { 2 } else { 1 }
    }

    /// Where the counter is in its period: the counts since it wrapped.
    fn position(&self) -> u64 {
        let (ctr, top) = (u64::from(self.ctr), u64::from(self.latched_top));
        if self.phase_correct() && self.down { 2 * top + 1 - ctr } else { ctr }
    }

    /// Put the counter `position` counts into its period.
    fn set_position(&mut self, position: u64) {
        let top = u64::from(self.latched_top);
        self.down = self.phase_correct() && position > top;
        let ctr = if self.down { 2 * top + 1 - position } else { position };
        self.ctr = ctr as u32;
    }

    /// The level of output `channel`, 0 for A and 1 for B: high while the
    /// counter is below the latched compare value, unless inverted.
    ///
    /// Figure 105: "When the input value is higher than the counter, the
    /// output is driven high. Otherwise, the output is low."
    fn level(&self, channel: usize) -> bool {
        let cc = self.latched_cc >> (16 * channel) & 0xFFFF;
        (self.ctr < cc) ^ (self.csr & A_INV << channel != 0)
    }

    /// The counts that the divider gives from `from` up to the edge
    /// `cycle`.
    fn counts(&self, cycle: u64) -> u64 {
        (self.sum + 16 * (cycle - self.from)) / self.divisor()
    }

    /// The edge of the `count`th count from `from`.
    fn edge_of(&self, count: u64) -> u64 {
        self.from + (count * self.divisor() - self.sum).div_ceil(16)
    }

    /// Take the copies of CC and TOP.
    fn latch(&mut self) {
        (self.latched_cc, self.latched_top) = (self.cc, self.top);
    }

    /// Count up to the edge `cycle`. Returns whether the counter wrapped,
    /// and the edge of the first wrap.
    fn advance(&mut self, cycle: u64) -> Option<u64> {
        if !self.enabled() {
            self.from = cycle;
            return None;
        }
        let counts = self.counts(cycle);
        let mut wrapped = None;
        let (position, period) = (self.position(), self.period());
        if position + counts < period {
            self.set_position(position + counts);
        } else {
            let first = period - position;
            wrapped = Some(self.edge_of(first));
            self.latch();
            self.set_position((counts - first) % self.period());
        }
        self.sum = self.sum + 16 * (cycle - self.from) - counts * self.divisor();
        self.from = cycle;
        wrapped
    }

    /// Start the divider at the edge `cycle`.
    fn restart(&mut self, cycle: u64) {
        (self.from, self.sum) = (cycle, 0);
    }

    /// The edge of the next count at which an output changes, or at which
    /// the counter wraps and `wrap` says the wrap is needed or the copies
    /// of CC and TOP change.
    fn next(&self, wrap: bool) -> Option<u64> {
        if !self.enabled() {
            return None;
        }
        let (top, period) = (u64::from(self.latched_top), self.period());
        // The positions in the period at which something happens.
        let mut positions = Vec::new();
        if wrap || (self.cc, self.top) != (self.latched_cc, self.latched_top) {
            positions.push(0);
        }
        for channel in 0..2 {
            let cc = u64::from(self.latched_cc >> (16 * channel) & 0xFFFF);
            if (1..=top).contains(&cc) {
                positions.push(cc);
                positions.push(if self.phase_correct() { 2 * top + 2 - cc } else { 0 });
            }
        }
        let position = self.position();
        let counts = positions
            .into_iter()
            .map(|at| if at > position { at - position } else { at + period - position });
        counts.min().map(|count| self.edge_of(count))
    }
}

#[derive(Clone)]
pub(crate) struct Pwm {
    /// The number of its interrupt.
    interrupt: u32,
    outputs: Outputs,
    slices: [Slice; SLICES],
    intr: u32,
    inte: u32,
    intf: u32,
    /// The levels the outputs are driven to, a bit each.
    driven: u16,
    /// How often RESETS had put the PWM into reset when the registers were
    /// last looked at.
    resets: u32,
}

impl Pwm {
    pub(crate) fn new(interrupt: u32, outputs: Outputs) -> Pwm {
        Pwm {
            interrupt,
            outputs,
            slices: [Slice::RESET; SLICES],
            intr: 0,
            inte: 0,
            intf: 0,
            driven: 0,
            resets: 0,
        }
    }

    /// The levels of the outputs, a bit each.
    fn levels(&self) -> u16 {
        let mut levels = 0;
        for (index, slice) in self.slices.iter().enumerate() {
            for channel in 0..2 {
                levels |= u16::from(slice.level(channel)) << (2 * index + channel);
            }
        }
        levels
    }

    /// Count up to the edge `cx.cycle`, and have the outputs driven as the
    /// counters say. A slice that wraps sets its bit in INTR.
    ///
    /// Section 4.5.2.7: "A slice generates an interrupt request each time
    /// its counter wraps (or, if CSR_PH_CORRECT is enabled, each time the
    /// counter returns to 0). This sets the flag corresponding to this
    /// slice in the raw interrupt status register, INTR".
    fn catch_up(&mut self, cx: &mut BusCx) {
        let resets = cx.shared::<Shared>().pwm_resets;
        if resets != self.resets {
            self.reset();
            self.resets = resets;
        }
        for (index, slice) in self.slices.iter_mut().enumerate() {
            if let Some(edge) = slice.advance(cx.cycle)
                && self.intr & 1 << index == 0
            {
                self.intr |= 1 << index;
                slice.wrapped_at = edge;
            }
        }
        self.publish(cx);
    }

    /// Have the outputs driven as the counters say.
    fn publish(&mut self, cx: &mut BusCx) {
        let levels = self.levels();
        if levels != self.driven {
            self.outputs.drive(levels, cx);
            self.driven = levels;
        }
    }

    /// The edge at which [`run`] has next to look at the slices.
    ///
    /// A wrap is needed where it raises the interrupt: the slice's bit in
    /// INTR is clear and in INTE set.
    fn next(&self) -> Option<u64> {
        let slices = self.slices.iter().enumerate();
        let wrap = |index: usize| (self.inte & !self.intr) & 1 << index != 0;
        slices.filter_map(|(index, slice)| slice.next(wrap(index))).min()
    }

    /// Enable or disable slice `index` at the edge `cycle`.
    fn set_enabled(&mut self, index: usize, enabled: bool, cycle: u64) -> Result<(), Refused> {
        let slice = &mut self.slices[index];
        if enabled && !slice.enabled() {
            if slice.ctr > slice.latched_top {
                return Err(Refused::Unmodelled("a counter above TOP while the slice runs"));
            }
            slice.restart(cycle);
            slice.csr |= CSR_EN;
        } else if !enabled {
            slice.csr &= !CSR_EN;
        }
        Ok(())
    }

    /// A write of `value` to CSR of slice `index`, at the edge `cycle`.
    fn write_csr(&mut self, index: usize, value: u32, cycle: u64) -> Result<(), Refused> {
        if value & (PH_ADV | PH_RET) != 0 {
            return Err(Refused::Unmodelled("phase advance or retard (PH_ADV, PH_RET)"));
        }
        if value & DIVMODE != 0 {
            return Err(Refused::Unmodelled("the B pin as an input (DIVMODE)"));
        }
        let slice = &mut self.slices[index];
        let changed = (slice.csr ^ value) & PH_CORRECT != 0;
        if changed && slice.enabled() && value & CSR_EN != 0 {
            return Err(Refused::Unmodelled("a change of PH_CORRECT while the slice runs"));
        }
        if changed {
            slice.down = false;
        }
        slice.csr = slice.csr & CSR_EN | value & CSR_BITS & !CSR_EN;
        self.set_enabled(index, value & CSR_EN != 0, cycle)
    }

    /// A write of `value` to register `register` of slice `index`, at the
    /// edge `cycle`.
    fn write_slice(
        &mut self,
        index: usize,
        register: u32,
        value: u32,
        cycle: u64,
    ) -> Result<(), Refused> {
        if register == CSR {
            return self.write_csr(index, value, cycle);
        }
        let slice = &mut self.slices[index];
        match register {
            DIV => {
                let div = value & DIV_BITS;
                if div >> 4 == 0 && div & 0xF != 0 {
                    return Err(Refused::Unmodelled("a divisor with an INT of 0 and a FRAC"));
                }
                slice.div = div;
                slice.restart(cycle);
            }
            CTR => {
                let ctr = value & 0xFFFF;
                if slice.enabled() && ctr > slice.latched_top {
                    return Err(Refused::Unmodelled("a counter above TOP while the slice runs"));
                }
                slice.ctr = ctr;
            }
            // "Software can modify its copy of the register at will, but the
            // changes are not captured by the PWM output until the next wrap"
            // (section 4.5.2.3).
            CC | TOP => {
                if register == CC {
                    slice.cc = value;
                } else {
                    slice.top = value & 0xFFFF;
                }
                if !slice.enabled() {
                    slice.latch();
                }
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}

/// Count, drive the outputs and raise the wrap interrupt. Again at the next
/// edge where something changes, or when a register is written.
pub(crate) async fn run(cx: Cx<Bus<Pwm>>) {
    loop {
        let next = cx.access(|pwm, bus| {
            if pwm.in_reset(bus) {
                return None;
            }
            pwm.block.catch_up(bus);
            pwm.block.next()
        });
        match next {
            Some(cycle) => drop(first([cx.until(cycle), cx.written()]).await),
            None => cx.written().await,
        }
    }
}

impl Block for Pwm {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.catch_up(cx);
        if offset < EN {
            let slice = &self.slices[(offset / SLICE_REGISTERS) as usize];
            return match offset % SLICE_REGISTERS {
                CSR => Ok(slice.csr),
                DIV => Ok(slice.div),
                CTR => Ok(slice.ctr),
                CC => Ok(slice.cc),
                _ => Ok(slice.top),
            };
        }
        match offset {
            EN => Ok(self.slices.iter().rev().fold(0, |en, slice| en << 1 | slice.csr & CSR_EN)),
            INTR => Ok(self.intr),
            INTE => Ok(self.inte),
            INTF => Ok(self.intf),
            // "Interrupt status after masking & forcing" (table 547).
            INTS => Ok(self.intr & self.inte | self.intf),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.catch_up(cx);
        let cycle = cx.cycle;
        if offset < EN {
            let index = (offset / SLICE_REGISTERS) as usize;
            self.write_slice(index, offset % SLICE_REGISTERS, value, cycle)?;
        } else {
            match offset {
                // "For each channel, there is only one physical EN register bit,
                // which can be accessed through here or CHx_CSR" (table 537).
                EN => {
                    let starts = |(index, slice): (usize, &Slice)| {
                        value >> index & 1 != 0 && !slice.enabled()
                    };
                    let mut started = self.slices.iter().enumerate().filter(|&s| starts(s));
                    if started.any(|(_, slice)| slice.ctr > slice.latched_top) {
                        let what = "a counter above TOP while the slice runs";
                        return Err(Refused::Unmodelled(what));
                    }
                    for index in 0..SLICES {
                        self.set_enabled(index, value >> index & 1 != 0, cycle)?;
                    }
                }
                // Write 1 to clear (table 544).
                INTR => self.intr &= !value,
                INTE => self.inte = value & SLICE_BITS,
                INTF => self.intf = value & SLICE_BITS,
                // Read-only in table 547, which does not say what a write does.
                INTS => return Err(Refused::Unmodelled("a write to the read-only INTS")),
                _ => return Err(Refused::NoModel),
            }
        }
        self.publish(cx);
        Ok(())
    }

    /// The outputs are driven low by RESETS when it puts the PWM into reset.
    fn reset(&mut self) {
        *self = Pwm { resets: self.resets, ..Pwm::new(self.interrupt, self.outputs) };
    }

    /// A wrap at one edge requests the interrupt from the next, as the
    /// timer's alarms do.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = (0..SLICES).any(|index| {
            let bit = 1 << index;
            self.intr & self.inte & bit != 0 && self.slices[index].wrapped_at < cycle
                || self.intf & bit != 0
        });
        if requested { 1 << self.interrupt } else { 0 }
    }
}
