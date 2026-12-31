//! The filter math accelerator (FMAC) of the STM32U5: RM0456 rev 7 chapter 26.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function ends the calculations and drives
//! the DMA requests.
//!
//! Three functions load the buffers X1, X2 and Y in the memory of 256
//! half-words. The filters, FIR and IIR, run until START is cleared. One
//! calculates an output sample whenever X1 has as many samples as there are
//! feed-forward coefficients and Y has space for it, and stalls otherwise. The
//! space of the oldest input sample is free as the output sample is written
//! (figures 117 and 118).
// TODO: measure on hardware: how long an output sample takes, for which the
// manual has no number (the model: a cycle for each coefficient, as there is
// one multiplier), and whether the products are cut to the 22 fractional bits
// of the accumulator one by one (the model: yes, downwards).
//!
//! X1FULL and YEMPTY go high 3 cycles after the access that fills X1 or
//! empties Y (section 26.4.6), and with them the interrupt goes away. The
//! requests to the DMA do not wait for that, as a transfer too many would
//! overflow X1.
//!
//! The memory holds nothing known until it is written, nor after a reset of the
//! peripheral or a Stop mode with PWR_CR2's PRAMPDS. To calculate with such a
//! half-word, or to read it, is a finding, and it counts as 0. An IIR filter
//! whose Y buffer was not loaded with as many samples as there are feedback
//! coefficients does so.
//!
//! Not modelled, and a fault:
//!
//! - a function with parameters or buffers outside what section 26.3 gives for
//!   it, or a reserved one
//! - a filter whose X2 buffer overlaps another, or whose X1 and Y buffers
//!   overlap, unless they are the same one for an FIR filter (section 26.3.8)
//! - with the same one, an input sample that takes the place of an output
//!   sample which is still to be read
//! - loading a buffer with interrupts or DMA requests on, which "it is
//!   recommended" to have off (section 26.3.5)
//! - starting a filter after another without a reset by FMAC_CR's RESET, as the
//!   manual does not say where the pointers are then
//! - writing FMAC_WDATA without a function that takes the data
//! - changing what cannot change while a function runs, and X2_BASE while a
//!   filter calculates
//! - Stop mode while a filter calculates.

use microsim_core::PeripheralFault;
use microsim_core::finding::{Finding, FindingKind};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;

use crate::dmamux::Requests;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod reg {
    pub const X1BUFCFG: u32 = 0x00;
    pub const X2BUFCFG: u32 = 0x04;
    pub const YBUFCFG: u32 = 0x08;
    pub const PARAM: u32 = 0x0C;
    pub const CR: u32 = 0x10;
    pub const SR: u32 = 0x14;
    pub const WDATA: u32 = 0x18;
    pub const RDATA: u32 = 0x1C;
}

// FMAC_X1BUFCFG, FMAC_X2BUFCFG and FMAC_YBUFCFG, sections 26.4.1 to 26.4.3.
const BASE: u32 = 0xFF;
const SIZE: u32 = 0xFF << 8;
/// FULL_WM and EMPTY_WM.
const WM: u32 = 0b11 << 24;

// FMAC_PARAM, section 26.4.4.
pub const START: u32 = 1 << 31;

// FMAC_CR, section 26.4.5.
pub const RIEN: u32 = 1 << 0;
pub const WIEN: u32 = 1 << 1;
pub const OVFLIEN: u32 = 1 << 2;
pub const UNFLIEN: u32 = 1 << 3;
pub const SATIEN: u32 = 1 << 4;
pub const DMAREN: u32 = 1 << 8;
pub const DMAWEN: u32 = 1 << 9;
pub const CLIPEN: u32 = 1 << 15;
pub const RESET: u32 = 1 << 16;
const DMA: u32 = DMAREN | DMAWEN;

// FMAC_SR, section 26.4.6.
pub const YEMPTY: u32 = 1 << 0;
pub const X1FULL: u32 = 1 << 1;
pub const OVFL: u32 = 1 << 8;
pub const UNFL: u32 = 1 << 9;
pub const SAT: u32 = 1 << 10;

/// The half-words of the memory, section 26.3.2.
const MEMORY: usize = 256;
/// The cycles until X1FULL or YEMPTY goes high, section 26.4.6.
const FLAG_DELAY: u64 = 3;

/// The registers of the FMAC, with the reset values of section 26.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "X1BUFCFG", offset: reg::X1BUFCFG, reset: Some(0) },
    ModelledRegister { name: "X2BUFCFG", offset: reg::X2BUFCFG, reset: Some(0) },
    ModelledRegister { name: "YBUFCFG", offset: reg::YBUFCFG, reset: Some(0) },
    ModelledRegister { name: "PARAM", offset: reg::PARAM, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(YEMPTY) },
    ModelledRegister { name: "WDATA", offset: reg::WDATA, reset: Some(0) },
    ModelledRegister { name: "RDATA", offset: reg::RDATA, reset: Some(0) },
];

/// Add the FMAC.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the FMAC has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        requests: Requests::named(&description.name, ["WRITE", "READ"], cx),
        memory: Memory { words: [None; MEMORY], losses: 0 },
        x1: Buffer(0),
        x2: Buffer(0),
        y: Buffer(0),
        param: 0,
        cr: 0,
        control: Control::RESET,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// End the calculations and drive the requests of the DMA.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        cx.access(|regs, cx| {
            regs.settle(cx);
            regs.requests_drive(cx);
        });
        let now = cx.now();
        let control = cx.regs(|regs| regs.control);
        let ends = control.running.map(|running| running.ends);
        let next = [ends, control.x1_full_from, control.y_empty_from].into_iter().flatten();
        let next = next.filter(|&cycle| cycle > now).min().map(|cycle| cx.until(cycle));
        first(next.into_iter().chain([cx.written()])).await;
    }
}

/// A buffer's configuration register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Buffer(u32);

impl Buffer {
    fn base(self) -> u32 {
        self.0 & BASE
    }

    fn size(self) -> u32 {
        (self.0 & SIZE) >> 8
    }

    /// FULL_WM's or EMPTY_WM's.
    fn threshold(self) -> u32 {
        1 << ((self.0 & WM) >> 24)
    }

    /// Whether it is in the memory. RM0456 rev 7 section 26.3.2 has "base
    /// address + buffer size must be less than 256", and yet the buffers fit
    /// within "0x00 to 0xFF". The model lets the last one be used.
    fn fits(self) -> bool {
        self.base() + self.size() <= MEMORY as u32
    }

    fn overlaps(self, other: Buffer) -> bool {
        self.base() < other.base() + other.size() && other.base() < self.base() + self.size()
    }
}

/// The samples in a circular buffer that are still in use: those in X1 to
/// calculate with, those in Y to be read.
#[derive(Clone, Copy, Debug, Default)]
struct Samples {
    /// The offset of the oldest.
    first: u32,
    count: u32,
}

impl Samples {
    /// Where in `buffer` the sample is that is `index` after the oldest. The
    /// sample after the last one is the next to be written.
    fn at(self, index: u32, buffer: Buffer) -> u32 {
        buffer.base() + (self.first + index) % buffer.size().max(1)
    }

    /// Let go of the oldest sample.
    fn drop_first(&mut self, buffer: Buffer) {
        self.first = (self.first + 1) % buffer.size().max(1);
        self.count -= 1;
    }
}

/// The local memory, with None for a half-word that holds nothing known.
#[derive(Clone)]
struct Memory {
    words: [Option<i16>; MEMORY],
    /// [`Shared::pram_losses`] as the FMAC saw it last.
    losses: u32,
}

impl Memory {
    /// Read the half-word at `at`, and note in `unwritten` if nothing has
    /// written it.
    fn read(&self, at: u32, unwritten: &mut bool) -> i16 {
        let word = self.words[at as usize % MEMORY];
        *unwritten |= word.is_none();
        word.unwrap_or(0)
    }

    fn write(&mut self, at: u32, value: i16) {
        self.words[at as usize % MEMORY] = Some(value);
    }
}

/// The accumulator of 26 bits, in q4.22, section 26.3.7.
#[derive(Clone, Copy, Debug, Default)]
struct Accumulator {
    value: i32,
    /// It has wrapped.
    is_saturated: bool,
}

impl Accumulator {
    /// Add the product of two numbers in q1.15.
    fn add(&mut self, x: i16, coefficient: i16) {
        let sum = self.value + ((i32::from(x) * i32::from(coefficient)) >> 8);
        // The sign extension of 26 bits.
        self.value = sum << 6 >> 6;
        self.is_saturated |= self.value != sum;
    }

    /// The output in q1.15 with a gain of 2^`gain`, clipped or cut.
    fn output(self, gain: u32, is_clipped: bool) -> i16 {
        let value = i64::from(self.value) << gain >> 7;
        if is_clipped { value.clamp(i16::MIN.into(), i16::MAX.into()) as i16 } else { value as i16 }
    }
}

/// The calculation of an output sample.
#[derive(Clone, Copy, Debug)]
struct Running {
    accumulator: Accumulator,
    ends: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Function {
    LoadX1,
    LoadX2,
    LoadY,
    /// A filter with as many feed-forward and feedback coefficients. An FIR
    /// filter has none of the latter.
    Filter {
        forward: u32,
        back: u32,
    },
}

/// What a reset by FMAC_CR's RESET puts back, besides FMAC_PARAM: the pointers,
/// the control logic and FMAC_SR.
#[derive(Clone, Copy, Debug)]
struct Control {
    function: Option<Function>,
    /// How many half-words were written since a function began to load a
    /// buffer.
    loaded: u32,
    /// The samples that were loaded into Y.
    y_loaded: u32,
    inputs: Samples,
    outputs: Samples,
    running: Option<Running>,
    /// A filter has started.
    has_run: bool,
    /// The cycles from which X1FULL and YEMPTY are high.
    x1_full_from: Option<u64>,
    y_empty_from: Option<u64>,
    /// OVFL, UNFL and SAT.
    errors: u32,
}

impl Control {
    const RESET: Control = Control {
        function: None,
        loaded: 0,
        y_loaded: 0,
        inputs: Samples { first: 0, count: 0 },
        outputs: Samples { first: 0, count: 0 },
        running: None,
        has_run: false,
        x1_full_from: None,
        y_empty_from: Some(0),
        errors: 0,
    };

    fn is_filter(&self) -> bool {
        matches!(self.function, Some(Function::Filter { .. }))
    }
}

/// The registers, the memory and what the control logic knows.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    /// The write and the read channel's.
    requests: Requests,
    memory: Memory,
    x1: Buffer,
    x2: Buffer,
    y: Buffer,
    param: u32,
    /// FMAC_CR without RESET.
    cr: u32,
    control: Control,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn unwritten_report(by: &'static str, cx: &mut BusCx) {
    let kind = FindingKind::UnwrittenMemory;
    cx.report(Finding { kind, net: None, time: cx.time(), by, component: () });
}

impl Regs {
    /// P, Q and R.
    fn parameters(&self) -> [u32; 3] {
        [0, 8, 16].map(|shift| self.param >> shift & 0xFF)
    }

    fn x1_free(&self) -> u32 {
        self.x1.size().saturating_sub(self.control.inputs.count)
    }

    /// Take what happened until `cx.cycle`: the end of a calculation, and a
    /// Stop mode without power for the memory.
    fn settle(&mut self, cx: &mut BusCx) {
        let losses = cx.shared::<Shared>().u5.pram_losses;
        if losses != self.memory.losses {
            self.memory = Memory { words: [None; MEMORY], losses };
        }
        while let Some(running) = self.control.running.filter(|running| cx.cycle >= running.ends) {
            self.control.running = None;
            let [_, _, gain] = self.parameters();
            if running.accumulator.is_saturated {
                self.control.errors |= SAT;
            }
            let output = running.accumulator.output(gain, self.cr & CLIPEN != 0);
            let at = self.control.outputs.at(self.control.outputs.count, self.y);
            self.memory.write(at, output);
            self.control.outputs.count += 1;
            self.control.inputs.drop_first(self.x1);
            self.flags_update(running.ends);
            self.calculation_start(running.ends, cx);
        }
    }

    /// Start to calculate the next output sample at `cycle`, if there are the
    /// samples and the space for it.
    fn calculation_start(&mut self, cycle: u64, cx: &mut BusCx) {
        let Some(Function::Filter { forward, back }) = self.control.function else { return };
        let Control { inputs, outputs, running, .. } = self.control;
        if running.is_some() || inputs.count < forward || outputs.count >= self.y.size() {
            return;
        }
        let mut accumulator = Accumulator::default();
        let mut unwritten = false;
        let mut coefficients = self.x2.base()..;
        // The newest sample is the one of the first coefficient.
        let inputs = (0..forward).rev().map(|index| inputs.at(index, self.x1));
        let next = outputs.count + self.y.size();
        let outputs = (1..=back).map(|age| outputs.at(next - age, self.y));
        for (sample, coefficient) in inputs.chain(outputs).zip(&mut coefficients) {
            let sample = self.memory.read(sample, &mut unwritten);
            accumulator.add(sample, self.memory.read(coefficient, &mut unwritten));
        }
        if unwritten {
            unwritten_report("the FMAC, which calculated with its memory", cx);
        }
        let ends = cycle + u64::from(forward + back);
        self.control.running = Some(Running { accumulator, ends });
    }

    /// Have X1FULL and YEMPTY follow the samples, which changed at `cycle`.
    fn flags_update(&mut self, cycle: u64) {
        let is_full = self.x1.size() != 0 && self.x1_free() < self.x1.threshold();
        let is_empty = self.control.outputs.count < self.y.threshold();
        let Control { x1_full_from, y_empty_from, .. } = &mut self.control;
        for (from, is_high) in [(x1_full_from, is_full), (y_empty_from, is_empty)] {
            *from = is_high.then(|| from.unwrap_or(cycle + FLAG_DELAY));
        }
    }

    /// FMAC_SR at `cycle`.
    fn status(&self, cycle: u64) -> u32 {
        let Control { x1_full_from, y_empty_from, errors, .. } = self.control;
        let flag = |from: Option<u64>, flag| match from {
            Some(from) if cycle >= from => flag,
            _ => 0,
        };
        errors | flag(x1_full_from, X1FULL) | flag(y_empty_from, YEMPTY)
    }

    /// Request the DMA while a filter has space for an input sample, and while
    /// it has an output sample.
    fn requests_drive(&mut self, cx: &mut BusCx) {
        let is_filter = self.control.is_filter();
        let write = is_filter && self.cr & DMAWEN != 0 && self.x1_free() > 0;
        let read = is_filter && self.cr & DMAREN != 0 && self.control.outputs.count > 0;
        for (driver, drive) in self.requests.changes([write, read]) {
            cx.drive(driver, drive);
        }
    }

    /// Take a new FMAC_X1BUFCFG, FMAC_X2BUFCFG or FMAC_YBUFCFG.
    fn buffer_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (buffer, wm) = match offset {
            reg::X1BUFCFG => (&mut self.x1, WM),
            reg::X2BUFCFG => (&mut self.x2, 0),
            _ => (&mut self.y, WM),
        };
        if value & !(BASE | SIZE | wm) != 0 {
            return refused("a reserved bit of a buffer configuration register of the FMAC");
        }
        let changes = value ^ buffer.0;
        *buffer = Buffer(value);
        if self.control.function.is_some() && changes != 0 {
            if offset != reg::X2BUFCFG || changes & SIZE != 0 || !self.control.is_filter() {
                return refused("changing a buffer of the FMAC while a function runs");
            }
            if self.control.running.is_some() {
                return refused("changing X2_BASE while the FMAC calculates");
            }
            self.buffers_check()?;
        }
        self.flags_update(cx.cycle);
        Ok(())
    }

    /// Take a new FMAC_PARAM, section 26.4.4.
    fn param_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.control.function.is_some() {
            if (value ^ self.param) & !START != 0 {
                return refused("changing FUNC, P, Q or R in FMAC_PARAM while a function runs");
            }
            if value & START == 0 {
                (self.control.function, self.control.running) = (None, None);
                self.param = value;
            }
            return Ok(());
        }
        self.param = value;
        if value & START != 0 {
            self.function_start()?;
            self.calculation_start(cx.cycle, cx);
        }
        Ok(())
    }

    /// Start the function of FMAC_PARAM.
    fn function_start(&mut self) -> Result<(), PeripheralFault> {
        let [p, q, r] = self.parameters();
        let (function, count, buffer) = match (self.param & !START) >> 24 {
            1 => (Function::LoadX1, p, self.x1),
            2 => (Function::LoadX2, p + q, self.x2),
            3 => (Function::LoadY, p, self.y),
            8 => return self.filter_start(p, 0, r),
            9 => return self.filter_start(p, q, r),
            _ => return refused("a reserved function of the FMAC (FMAC_PARAM FUNC)"),
        };
        if count == 0 || count > buffer.size() || !buffer.fits() {
            return refused("loading nothing or more than fits into a buffer of the FMAC");
        }
        if self.cr & (RIEN | WIEN | DMA) != 0 {
            return refused("loading a buffer of the FMAC with interrupts or DMA requests on");
        }
        (self.control.function, self.control.loaded) = (Some(function), 0);
        Ok(())
    }

    /// Start a filter, sections 26.3.6, 26.3.8 and 26.3.9.
    fn filter_start(&mut self, forward: u32, back: u32, r: u32) -> Result<(), PeripheralFault> {
        let is_iir = self.param >> 24 & 1 != 0;
        let (forwards, backs) = if is_iir { (2..=64, 1..=63) } else { (2..=127, 0..=0) };
        if !forwards.contains(&forward) || !backs.contains(&back) || r > 7 {
            return refused("a filter of the FMAC with a P, Q or R outside its range");
        }
        if self.control.has_run {
            return refused("a filter of the FMAC after another without a RESET in FMAC_CR");
        }
        if self.cr & DMAWEN != 0 && self.x1.threshold() != 1
            || self.cr & DMAREN != 0 && self.y.threshold() != 1
        {
            return refused("a DMA request of the FMAC with a watermark other than 1");
        }
        if self.control.y_loaded > back {
            return refused("a filter with more samples loaded into Y than it has coefficients");
        }
        self.control.function = Some(Function::Filter { forward, back });
        self.buffers_check()?;
        self.control.has_run = true;
        // Section 26.3.9: "The first output sample is written into the Y buffer
        // at Y_BASE + M".
        self.control.outputs = Samples { first: back, count: 0 };
        Ok(())
    }

    /// Whether the buffers fit the filter that runs.
    fn buffers_check(&self) -> Result<(), PeripheralFault> {
        let Some(Function::Filter { forward, back }) = self.control.function else {
            return Ok(());
        };
        let Regs { x1, x2, y, .. } = *self;
        if x1.size() < (forward + x1.threshold() - 1).max(self.control.inputs.count)
            || x2.size() < forward + back
            || y.size() < back + y.threshold()
        {
            return refused("a filter with a buffer that is too small for it or its watermark");
        }
        if ![x1, x2, y].into_iter().all(Buffer::fits) {
            return refused("a filter with a buffer beyond the memory of the FMAC");
        }
        let is_one = back == 0 && self.is_in_place();
        if x2.overlaps(x1) || x2.overlaps(y) || x1.overlaps(y) && !is_one {
            return refused("a filter whose buffers overlap");
        }
        Ok(())
    }

    /// Whether the output samples take the places of the input samples, section
    /// 26.3.8.
    fn is_in_place(&self) -> bool {
        (self.x1.base(), self.x1.size()) == (self.y.base(), self.y.size())
    }

    /// Take a new FMAC_CR, section 26.4.5.
    fn cr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let enables = RIEN | WIEN | OVFLIEN | UNFLIEN | SATIEN | DMA | CLIPEN;
        if value & !(enables | RESET) != 0 {
            return refused("a reserved bit of FMAC_CR");
        }
        if value & RESET != 0 {
            (self.param, self.control) = (0, Control::RESET);
        }
        let changes = value ^ self.cr;
        if self.control.function.is_some() && changes & DMA != 0 {
            return refused("changing DMAREN or DMAWEN in FMAC_CR while a function runs");
        }
        if self.control.function.is_some_and(|_| !self.control.is_filter())
            && changes & (RIEN | WIEN) != 0
        {
            return refused("loading a buffer of the FMAC with interrupts or DMA requests on");
        }
        self.cr = value & !RESET;
        Ok(())
    }

    /// Take a half-word for the buffer that is loaded, or an input sample.
    fn data_write(&mut self, value: i16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let [p, q, _] = self.parameters();
        let control = &mut self.control;
        let (buffer, count) = match control.function {
            None => return refused("writing FMAC_WDATA without a function that takes it"),
            Some(Function::LoadX1) => (self.x1, p),
            Some(Function::LoadX2) => (self.x2, p + q),
            Some(Function::LoadY) => (self.y, p),
            Some(Function::Filter { .. }) => return self.input_write(value, cx),
        };
        self.memory.write(buffer.base() + control.loaded, value);
        control.loaded += 1;
        match control.function {
            Some(Function::LoadX1) => {
                control.inputs = Samples { first: 0, count: control.loaded };
            }
            Some(Function::LoadY) => {
                control.y_loaded = control.loaded;
                // Section 26.3.5: "The read pointer points to the address
                // Y_BASE
                // + N when the function completes."
                control.outputs = Samples { first: control.loaded, count: 0 };
            }
            _ => {}
        }
        if control.loaded == count {
            control.function = None;
            self.param &= !START;
        }
        self.flags_update(cx.cycle);
        Ok(())
    }

    fn input_write(&mut self, value: i16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.x1_free() == 0 {
            // Section 26.3.3: "the write data is ignored".
            self.control.errors |= OVFL;
            return Ok(());
        }
        let Control { inputs, outputs, .. } = self.control;
        let at = inputs.at(inputs.count, self.x1);
        let mut unread = (0..outputs.count).map(|index| outputs.at(index, self.y));
        if unread.any(|output| output == at) {
            return refused("an input sample of the FMAC in the place of an unread output sample");
        }
        self.memory.write(at, value);
        self.control.inputs.count += 1;
        self.flags_update(cx.cycle);
        self.calculation_start(cx.cycle, cx);
        Ok(())
    }

    /// Read the oldest output sample, or without one what is in its place.
    fn output_read(&mut self, cx: &mut BusCx) -> u32 {
        let mut unwritten = false;
        let output = self.memory.read(self.control.outputs.at(0, self.y), &mut unwritten);
        if unwritten {
            unwritten_report("a read of FMAC_RDATA without an output sample", cx);
        }
        if self.control.outputs.count == 0 {
            self.control.errors |= UNFL;
        } else {
            self.control.outputs.drop_first(self.y);
            self.flags_update(cx.cycle);
            self.calculation_start(cx.cycle, cx);
        }
        u32::from(output as u16)
    }
}

/// Section 26.4: the data registers have "word and half-word access", the
/// others only of a word.
fn size_check(offset: u32, size: Size) -> Result<(), PeripheralFault> {
    match (offset, size) {
        (_, Size::Word) | (reg::WDATA | reg::RDATA, Size::Half) => Ok(()),
        _ => refused("an access to a register of the FMAC of a size that it does not have"),
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        size_check(offset, size)?;
        self.settle(cx);
        match offset {
            reg::X1BUFCFG => Ok(self.x1.0),
            reg::X2BUFCFG => Ok(self.x2.0),
            reg::YBUFCFG => Ok(self.y.0),
            reg::PARAM => Ok(self.param),
            reg::CR => Ok(self.cr),
            reg::SR => Ok(self.status(cx.cycle)),
            reg::WDATA => refused("reading FMAC_WDATA, which is write-only"),
            reg::RDATA => {
                cx.wake();
                Ok(self.output_read(cx))
            }
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        size_check(offset, size)?;
        self.settle(cx);
        match offset {
            reg::X1BUFCFG | reg::X2BUFCFG | reg::YBUFCFG => self.buffer_write(offset, value, cx),
            reg::PARAM => self.param_write(value, cx),
            reg::CR => self.cr_write(value),
            reg::WDATA => self.data_write(value as i16, cx),
            // Read-only.
            reg::SR | reg::RDATA => Ok(()),
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    /// Section 26.4.5: with WIEN while X1FULL is clear, with RIEN while YEMPTY
    /// is, and with the errors' flags.
    ///
    /// The first two are of a filter that runs, as in figure 117.
    fn interrupts(&self, cycle: u64) -> u64 {
        let status = self.status(cycle);
        let is_on = |enable: u32| self.cr & enable != 0;
        let is_requested = self.control.is_filter()
            && (is_on(WIEN) && status & X1FULL == 0 || is_on(RIEN) && status & YEMPTY == 0)
            || is_on(OVFLIEN) && status & OVFL != 0
            || is_on(UNFLIEN) && status & UNFL != 0
            || is_on(SATIEN) && status & SAT != 0;
        if is_requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.control.running.is_some_and(|running| cx.cycle < running.ends) {
            return refused("Stop mode while the FMAC calculates");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
