//! The LCD controller of the PY32F040: PY32F040 Reference Manual V0.2 ("RM")
//! chapter 15.
//!
//! It drives the glass of a passive display with up to 8 COMs and 40 SEGs. An
//! async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function goes from one half of a slot to the next.
//!
//! A frame has a slot for each COM that DUTY in LCD_CR0 gives. A slot is a
//! period of the scan frequency, LCDCLK, counted in periods of the low-speed
//! clock LSC. In its first half the COM whose turn it is has the full voltage
//! VLCD, and the SEGs whose dots are lit have 0 V. In the second half every
//! voltage V is VLCD - V, so that the glass sees no DC (figures 15-2 to 15-10).
//! The other COMs and the SEGs whose dots are dark have the voltages between
//! them, thirds or halves of VLCD as BIAS has it. Contrast makes VLCD a part of
//! VCC (table 15-2).
//!
//! The pins that LCD_POEN0 and LCD_POEN1 enable carry their voltages whatever
//! the mode of their GPIO, which firmware sets to analog. A pin that has its
//! voltage from the divider in the chip has a resistance in series, which BSEL
//! selects.
// TODO: measure on hardware: the resistance of each voltage. The PY32F040
// Datasheet V1.1 table 5-31 has that of the whole divider. The model takes a
// quarter of it for every pin, as at the middle of a divider in halves.
//!
//! The first slot starts at the first edge of the LSC after EN. A dot that
//! changes in the display RAM shows from the next half of a slot on. VCC counts
//! as it is at the start of a half. Without EN the pins are let go.
// TODO: measure on hardware: all three, and what the pins do without EN.
//!
//! INTF rises at the end of every BLINKCNT + 1 frames, and requests the
//! interrupt with IE. The LCD controller goes on in Stop mode (RM table 6-2).
//!
//! The application note AN1034E V1.7 section 9 has two limits, which are
//! findings to break while EN is set: a second write of the same LCD_RAMx less
//! than 2 PCLK and 1 LSC after the first, and Stop mode less than 2 LSC after a
//! write of an LCD_RAMx.
//!
//! The PY32F040-E's is the PY32F040's but for this, by the PY32F040-E Reference
//! Manual V0.2 chapter 16 and the PY32F040-E Datasheet V1.2:
//!
//! - SEG0 and the COMs are on other pins, and the contrasts are a little
//!   different (table 16-2).
//! - Two writes of the same LCD_RAMx need 2 LSC between them (section 16.10.6),
//!   and AN1034E is not about it, so Stop mode has no limit.
//!
//! Not modelled, and a fault:
//!
//! - the external divider, BSEL 000, with the pins VLCDH and VLCD1 to VLCD3
//! - BLINKEN. RM does not say when the display is dark.
//! - DMAEN. RM does not say when the request ends.
//! - 1/6 and 1/8 duty with 1/2 bias, for which RM has no waveform
//! - EN without LSCOEN in RCC_BDCR, or with the oscillator of the LSC off
//! - with EN set: a COM enabled that DUTY does not have, SEG32 to SEG35 with
//!   MUX set, and changes of DUTY, BIAS, LCDCLK and MODE
//! - stopping the controller's clock with EN set
//! - Stop mode with IE set, as RM does not say whether the interrupt wakes the
//!   chip
//! - reserved bits and values, and accesses narrower than a word
//!
//! The reserved bits of LCD_POEN1 are ignored, as Puya's example LCD_Display
//! sets them.

use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::kernel::Kernel;

pub mod reg {
    pub const CR0: u32 = 0x00;
    pub const CR1: u32 = 0x04;
    pub const INTCLR: u32 = 0x08;
    pub const POEN0: u32 = 0x0C;
    pub const POEN1: u32 = 0x10;
    pub const RAM0: u32 = 0x14;
    #[cfg(test)]
    pub const RAM8: u32 = 0x34;
    pub const RAM15: u32 = 0x50;
}

// LCD_CR0, section 15.10.1.
pub const EN: u32 = 1 << 0;
pub const LCDCLK: u32 = 0b11 << 1;
/// 1/2 bias, and 1/3 without it.
pub const BIAS: u32 = 1 << 5;
pub const DUTY: u32 = 0b111 << 6;
pub const BSEL: u32 = 0b111 << 9;
pub const CONTRAST: u32 = 0xF << 12;

// LCD_CR1, section 15.10.2.
pub const BLINKCNT: u32 = 0x3F;
pub const BLINKEN: u32 = 1 << 6;
pub const MODE: u32 = 1 << 8;
pub const IE: u32 = 1 << 9;
pub const DMAEN: u32 = 1 << 10;
pub const INTF: u32 = 1 << 11;

/// In LCD_INTCLR, section 15.10.3: "write 0 clear, write 1 invalid".
pub const INTF_CLR: u32 = 1 << 10;

/// In LCD_POEN1, section 15.10.5.
pub const MUX: u32 = 1 << 12;
const POEN1_BITS: u32 = 0x1FFF;

const CR0_RESET: u32 = 0xC2;

/// The registers, with the reset values of section 15.10.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR0", offset: reg::CR0, reset: Some(CR0_RESET) },
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "INTCLR", offset: reg::INTCLR, reset: Some(INTF_CLR) },
    ModelledRegister { name: "POEN0", offset: reg::POEN0, reset: Some(u32::MAX) },
    ModelledRegister { name: "POEN1", offset: reg::POEN1, reset: Some(POEN1_BITS) },
    ram("RAM0", 0),
    ram("RAM1", 1),
    ram("RAM2", 2),
    ram("RAM3", 3),
    ram("RAM4", 4),
    ram("RAM5", 5),
    ram("RAM6", 6),
    ram("RAM7", 7),
    ram("RAM8", 8),
    ram("RAM9", 9),
    ram("RAM10", 10),
    ram("RAM11", 11),
    ram("RAM12", 12),
    ram("RAM13", 13),
    ram("RAM14", 14),
    ram("RAM15", 15),
];

const fn ram(name: &'static str, index: u32) -> ModelledRegister {
    ModelledRegister { name, offset: reg::RAM0 + 4 * index, reset: Some(0) }
}

/// The pins of SEG0 to SEG39 and then of COM0 to COM3. PY32F040 Datasheet V1.1
/// table 3-1. SEG36 to SEG39 are COM7 to COM4 as well.
const PINS: [(char, usize); 44] = [
    ('A', 8),
    ('C', 9),
    ('C', 8),
    ('C', 7),
    ('C', 6),
    ('B', 15),
    ('B', 14),
    ('B', 13),
    ('B', 12),
    ('B', 11),
    ('B', 10),
    ('B', 2),
    ('B', 1),
    ('B', 0),
    ('C', 5),
    ('C', 4),
    ('A', 7),
    ('A', 6),
    ('A', 5),
    ('A', 4),
    ('A', 3),
    ('A', 2),
    ('A', 1),
    ('A', 0),
    ('C', 3),
    ('C', 2),
    ('C', 1),
    ('C', 0),
    ('B', 9),
    ('B', 8),
    ('F', 8),
    ('B', 7),
    ('B', 6),
    ('B', 5),
    ('B', 4),
    ('B', 3),
    ('F', 7),
    ('C', 12),
    ('C', 11),
    ('C', 10),
    ('A', 9),
    ('A', 10),
    ('A', 11),
    ('A', 12),
];

/// The same on the PY32F040-E: PY32F040-E Datasheet V1.2 table 3-2, in which
/// SEG0 and the COMs are elsewhere.
const E_PINS: [(char, usize); 44] = {
    let mut pins = PINS;
    pins[0] = ('A', 11);
    pins[SEGS] = ('A', 8);
    pins[SEGS + 1] = ('A', 9);
    pins[SEGS + 2] = ('A', 10);
    pins[SEGS + 3] = ('F', 5);
    pins
};
const SEGS: usize = 40;

/// BSEL of the divider in the chip and its resistance in ohms: section 15.10.1,
/// and RH, RM and RL in table 5-31 of the PY32F040 Datasheet V1.1.
const DIVIDERS: [(u32, f64); 3] =
    [(0b100 << 9, 1_080_000.0), (0b010 << 9, 540_000.0), (0b110 << 9, 360_000.0)];

/// VLCD in hundredths of VCC for each Contrast, with 1/3 and with 1/2 bias.
/// Table 15-2.
const VLCD: [[i64; 16]; 2] = [
    [100, 94, 90, 85, 81, 78, 75, 72, 70, 67, 65, 63, 61, 59, 57, 55],
    [100, 92, 85, 80, 75, 70, 66, 63, 61, 58, 55, 53, 51, 48, 47, 45],
];

/// The same on the PY32F040-E: PY32F040-E Reference Manual V0.2 table 16-2.
const E_VLCD: [[i64; 16]; 2] = [
    [100, 95, 90, 86, 82, 78, 75, 72, 69, 67, 64, 62, 60, 58, 56, 55],
    [100, 92, 86, 80, 75, 71, 67, 63, 60, 57, 55, 52, 50, 48, 46, 44],
];

/// What the LCD controllers of the chips differ in.
struct Traits {
    pins: [(char, usize); 44],
    vlcd: [[i64; 16]; 2],
    /// The periods of the LSC and of PCLK between two writes of an LCD_RAMx,
    /// and what a write before that is reported as.
    rewrite: (u64, u64, &'static str),
    /// The periods of the LSC from a write of an LCD_RAMx to Stop mode.
    settle: u64,
}

const F040: Traits = Traits {
    pins: PINS,
    vlcd: VLCD,
    rewrite: (1, 2, "a write of an LCD_RAMx less than 2 PCLK and 1 LSC after the last"),
    settle: 2,
};

const F040_E: Traits = Traits {
    pins: E_PINS,
    vlcd: E_VLCD,
    rewrite: (2, 0, "a write of an LCD_RAMx less than 2 LSC after the last"),
    settle: 0,
};

/// Add the LCD controller.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F040, description, cx);
}

/// Add the PY32F040-E's LCD controller.
pub fn f040_e_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F040_E, description, cx);
}

fn add_with(traits: &'static Traits, description: &PeripheralDescription, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else {
        panic!("the LCD controller has one interrupt")
    };
    let pins = traits.pins.map(|(port, pin)| {
        let net = cx.shared.inputs[&port].pads[pin].net;
        DIVIDERS.map(|(_, ohms)| {
            let through = ohms / 4.0;
            let electrical = Electrical { low: through, high: through, ..Electrical::PLACEHOLDER };
            cx.sim.driver_add(net, electrical)
        })
    });
    let regs = Regs {
        traits,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        rails: cx.sim.rails(cx.sim.component()).expect("the chip has rails"),
        pins: Arc::new(pins),
        cr0: CR0_RESET,
        cr1: 0,
        poen: [u32::MAX, POEN1_BITS],
        ram: [0; 16],
        written: [None; 16],
        intf: false,
        raised_at: 0,
        scan: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Go through the halves of the slots while EN is set.
async fn behaviour(cx: Cx<Regs>) {
    // A reset lets the pins go.
    cx.access(|regs, bus| regs.show(bus)).expect("VCC does not matter to them");
    loop {
        match cx.access(Regs::step) {
            Some(wake) => {
                first([cx.until(wake), cx.written(), cx.clock_changed()]).await;
            }
            None => cx.written().await,
        }
    }
}

/// What goes on while EN is set. Edges are those of the LSC.
#[derive(Clone, Copy)]
struct Scan {
    lsc: Kernel,
    /// The edge at which the first slot starts.
    from: u64,
    /// The edges of half a slot.
    half: u64,
    /// The half of a slot that shows, counted from the first.
    shown: Option<u64>,
    /// The frames that ended since INTF last rose.
    frames: u32,
}

/// The registers, and where the scan is.
#[derive(Clone)]
pub struct Regs {
    traits: &'static Traits,
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    rails: Rails,
    /// For each of [`PINS`], a driver for each of [`DIVIDERS`].
    pins: Arc<[[DriverId; 3]; 44]>,
    cr0: u32,
    /// Without INTF.
    cr1: u32,
    poen: [u32; 2],
    ram: [u32; 16],
    /// When each of `ram` was last written with EN set.
    written: [Option<Time>; 16],
    intf: bool,
    /// The cycle at which INTF last rose. It requests the interrupt from the
    /// next.
    raised_at: u64,
    scan: Option<Scan>,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// How many COMs DUTY gives. Section 15.10.1.
fn coms(cr0: u32) -> Option<usize> {
    [Some(1), Some(2), Some(3), Some(4), None, Some(6), None, Some(8)][((cr0 & DUTY) >> 6) as usize]
}

/// The index in [`DIVIDERS`] that BSEL selects.
fn divider(cr0: u32) -> Option<usize> {
    DIVIDERS.iter().position(|&(bsel, _)| cr0 & BSEL == bsel)
}

/// The COM that pin `index` of [`PINS`] is with `coms` of them, if it is not a
/// SEG.
///
/// Section 15.10.5: "SEG COM pin function selection is determined by CR0.DUTY".
/// The glossary of section 15.1 has 4 COMs with 40 SEGs, and 8 with 36.
///
/// The pins of COM6 and COM7 are SEG37 and SEG36 at 1/6 duty (figures 15-13 and
/// 15-17).
fn com_of(index: usize, coms: usize) -> Option<usize> {
    match index {
        SEGS.. => Some(index - SEGS),
        36.. if coms > 4 && 43 - index < coms => Some(43 - index),
        _ => None,
    }
}

impl Regs {
    fn is_on(&self) -> bool {
        self.cr0 & EN != 0
    }

    /// Whether LCD_POEN0 or LCD_POEN1 enable pin `index` of [`PINS`].
    fn is_enabled(&self, index: usize) -> bool {
        self.poen[index / 32] >> (index % 32) & 1 == 0
    }

    /// The bit of the display RAM for a dot. Figures 15-12 to 15-19.
    fn is_lit(&self, com: usize, seg: usize) -> bool {
        let (word, bit) = match (self.cr1 & MODE != 0, seg < 32) {
            (true, true) => (com, seg),
            (true, false) => (8 + com, seg - 32),
            (false, true) => (seg / 4, seg % 4 * 8 + com),
            (false, false) => (8 + seg - 32, com),
        };
        self.ram[word] >> bit & 1 != 0
    }

    /// The voltage of pin `index` in half `half` of the scan, in sixths of
    /// VLCD.
    fn sixths(&self, index: usize, half: u64) -> i64 {
        let coms = coms(self.cr0).expect("checked with EN");
        let turn = (half / 2) as usize % coms;
        let halves = self.cr0 & BIAS != 0;
        let first = match com_of(index, coms) {
            Some(com) if com == turn => 6,
            Some(_) if halves => 3,
            Some(_) => 2,
            None if self.is_lit(turn, index) => 0,
            // With a single COM there is nothing between 0 V and VLCD.
            None if halves || coms == 1 => 6,
            None => 4,
        };
        if half.is_multiple_of(2) { first } else { 6 - first }
    }

    /// Drive the pins as the half that shows has them.
    fn show(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shown = self.scan.and_then(|scan| scan.shown);
        let vlcd = if shown.is_some() {
            let Some(vcc) = cx.nets.voltage(self.rails.vcc, self.rails.gnd) else {
                return refused("the LCD controller with no voltage known for VCC");
            };
            let bias = usize::from(self.cr0 & BIAS != 0);
            let percent = self.traits.vlcd[bias][((self.cr0 & CONTRAST) >> 12) as usize];
            (vcc * 1e6).round() as i64 * percent / 100
        } else {
            0
        };
        let selected = divider(self.cr0);
        for (index, drivers) in self.pins.iter().enumerate() {
            let drive = match shown {
                Some(half) if self.is_enabled(index) => {
                    Drive::Voltage(Voltage::from_uv(vlcd * self.sixths(index, half) / 6))
                }
                _ => Drive::HighZ,
            };
            for (which, &driver) in drivers.iter().enumerate() {
                cx.drive(driver, if selected == Some(which) { drive } else { Drive::HighZ });
            }
        }
        Ok(())
    }

    /// Go on to the half of a slot that the cycle being processed is in. The
    /// next cycle at which something happens, if EN is set.
    fn step(&mut self, cx: &mut BusCx) -> Option<u64> {
        let mut scan = self.scan?;
        let now = scan.lsc.now(cx).filter(|&now| now >= scan.from);
        let half = now.map(|now| (now - scan.from) / scan.half);
        if half != scan.shown {
            let halves = 2 * coms(self.cr0).expect("checked with EN") as u64;
            let frame = |half: Option<u64>| half.unwrap_or(0) / halves;
            for _ in frame(scan.shown)..frame(half) {
                scan.frames += 1;
                if scan.frames > self.cr1 & BLINKCNT {
                    scan.frames = 0;
                    (self.intf, self.raised_at) = (true, cx.cycle);
                }
            }
            scan.shown = half;
            self.scan = Some(scan);
            if let Err(fault) = self.show(cx) {
                cx.fault(fault);
            }
        }
        let next = scan.from + half.map_or(0, |half| (half + 1) * scan.half);
        let requests = (self.raised_at == cx.cycle).then_some(cx.cycle + 1);
        Some(requests.into_iter().fold(scan.lsc.cycle_of(next, cx), u64::min))
    }

    /// Whether `time` is less than `lsc` periods of the LSC and `pclk` of PCLK
    /// ago.
    fn is_recent(&self, time: Option<Time>, lsc: u64, pclk: u64, cx: &BusCx) -> bool {
        let Some((time, scan)) = time.zip(self.scan) else { return false };
        let shared = cx.shared::<Shared>();
        let hz = match (scan.lsc, &shared.lse) {
            (Kernel::Lse, Some(lse)) => lse.hz(),
            _ => shared.lsi.hz(),
        };
        let cycle = cx.clock.edge_at_or_after(time);
        let end = time + Time::from_ps(lsc * 1_000_000_000_000 / hz);
        cx.time() < cx.clock.time_of_edge(cx.clock.edge_at_or_after(end))
            || cx.cycle < cycle + pclk * shared.clocks.apb_divider()
    }

    // ---- registers ----

    /// Refuse what the model does not cover while EN is set.
    fn setup_check(&self, cr0: u32, poen: [u32; 2]) -> Result<(), PeripheralFault> {
        let Some(coms) = coms(cr0) else { return refused("a reserved DUTY of LCD_CR0") };
        if cr0 & BSEL == 0 {
            return refused("the LCD controller with an external divider (LCD_CR0 BSEL = 000)");
        }
        if divider(cr0).is_none() {
            return refused("a reserved BSEL of LCD_CR0");
        }
        if cr0 & BIAS != 0 && coms > 4 {
            return refused("the LCD controller at 1/6 or 1/8 duty with 1/2 bias");
        }
        // SEG32 to SEG35 are the low bits. RM table 15-3 has MUX at 1 only with
        // them off, and Puya's example clears it for the internal divider.
        if poen[1] & MUX != 0 && poen[1] & 0xF != 0xF {
            return refused("SEG32 to SEG35 with MUX set in LCD_POEN1");
        }
        let enabled = (0..PINS.len()).filter(|index| poen[index / 32] >> (index % 32) & 1 == 0);
        if enabled.filter_map(|index| com_of(index, coms)).any(|com| com >= coms) {
            return refused("a COM enabled in LCD_POEN1 that LCD_CR0's DUTY does not have");
        }
        Ok(())
    }

    fn cr0_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CONTRAST | BSEL | DUTY | BIAS | LCDCLK | EN) != 0 {
            return refused("a reserved bit of LCD_CR0");
        }
        let changed = self.cr0 ^ value;
        if self.cr0 & value & EN != 0 && changed & (DUTY | BIAS | LCDCLK) != 0 {
            return refused("a change of LCD_CR0's DUTY, BIAS or LCDCLK while EN is set");
        }
        if value & EN != 0 {
            self.setup_check(value, self.poen)?;
        }
        if changed & EN != 0 {
            let on = value & EN != 0;
            self.scan = if on { Some(Regs::start(value, cx)?) } else { None };
            self.written = [None; 16];
            let hold = Hold::Unstoppable("stopping the clock of the LCD controller with EN set");
            let hold = if on { hold } else { Hold::Idle };
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
        self.cr0 = value;
        self.show(cx)
    }

    /// The scan that EN starts in the cycle being processed.
    fn start(cr0: u32, cx: &BusCx) -> Result<Scan, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if !shared.lsc_is_on {
            return refused("the LCD controller without its clock, the LSC (RCC_BDCR LSCOEN)");
        }
        let lsc = if shared.lsc_is_lse { Kernel::Lse } else { Kernel::Lsi };
        if !lsc.is_running(cx) {
            return refused("the LCD controller with the oscillator of its clock LSC off");
        }
        // 64 Hz to 512 Hz of a clock of 32.768 kHz.
        let half = 256 >> ((cr0 & LCDCLK) >> 1);
        Ok(Scan { lsc, from: lsc.after(1, cx), half, shown: None, frames: 0 })
    }

    fn cr1_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        // INTF is read-only.
        let value = value & !INTF;
        if value & !(BLINKCNT | BLINKEN | MODE | IE | DMAEN) != 0 {
            return refused("a reserved bit of LCD_CR1");
        }
        if value & BLINKEN != 0 {
            return refused("the LCD controller's blinking (LCD_CR1 BLINKEN)");
        }
        if value & DMAEN != 0 {
            return refused("the LCD controller's DMA request (LCD_CR1 DMAEN)");
        }
        if self.is_on() && (self.cr1 ^ value) & MODE != 0 {
            return refused("a change of LCD_CR1's MODE while EN is set");
        }
        self.cr1 = value;
        Ok(())
    }

    fn poen_write(
        &mut self,
        which: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let mut poen = self.poen;
        poen[which] = value;
        if self.is_on() {
            self.setup_check(self.cr0, poen)?;
        }
        self.poen = poen;
        self.show(cx)
    }

    fn ram_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if index >= 8 && value > 0xFF {
            return refused("a reserved bit of LCD_RAM8 to LCD_RAM15");
        }
        let (lsc, pclk, by) = self.traits.rewrite;
        if self.is_recent(self.written[index], lsc, pclk, cx) {
            cx.report(Finding::erratum(cx.time(), by));
        }
        if self.is_on() {
            self.written[index] = Some(cx.time());
        }
        self.ram[index] = value;
        Ok(())
    }

    /// The offset of the register that an access is to.
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the LCD controller with its clock disabled in RCC_APBENR2");
        }
        if size != Size::Word {
            return refused("an access to the LCD controller narrower than a word");
        }
        Ok(addr - self.base)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match self.check(addr, size, cx)? {
            reg::CR0 => self.cr0,
            reg::CR1 => self.cr1 | if self.intf { INTF } else { 0 },
            reg::INTCLR => INTF_CLR,
            reg::POEN0 => self.poen[0],
            reg::POEN1 => self.poen[1],
            offset @ reg::RAM0..=reg::RAM15 if offset % 4 == 0 => {
                self.ram[((offset - reg::RAM0) / 4) as usize]
            }
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.check(addr, size, cx)? {
            reg::CR0 => self.cr0_write(value, cx),
            reg::CR1 => self.cr1_write(value),
            reg::INTCLR if value & !INTF_CLR != 0 => refused("a reserved bit of LCD_INTCLR"),
            reg::INTCLR => {
                self.intf &= value & INTF_CLR != 0;
                Ok(())
            }
            reg::POEN0 => self.poen_write(0, value, cx),
            reg::POEN1 => self.poen_write(1, value & POEN1_BITS, cx),
            offset @ reg::RAM0..=reg::RAM15 if offset % 4 == 0 => {
                self.ram_write(((offset - reg::RAM0) / 4) as usize, value, cx)
            }
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.intf && self.cr1 & IE != 0 && self.raised_at < cycle;
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            return Ok(false);
        }
        if self.cr1 & IE != 0 && (self.is_on() || self.intf) {
            return refused("Stop mode with the LCD controller's interrupt on (LCD_CR1 IE)");
        }
        let last = self.written.into_iter().flatten().max();
        if self.traits.settle > 0 && self.is_recent(last, self.traits.settle, 0, cx) {
            let by = "Stop mode less than 2 LSC after a write of an LCD_RAMx";
            cx.report(Finding::erratum(cx.time(), by));
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        self.show(cx)
    }
}

#[cfg(test)]
mod tests;
