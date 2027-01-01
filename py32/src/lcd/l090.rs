//! The LCD controller of the PY32L090: PY32L090 Reference Manual (Chinese) V0.2
//! ("RM") chapter 16.
//!
//! It drives up to 8 COMs and 40 SEGs, as the PY32F040's does ([`super`]), with
//! the same places of the dots in the display RAM. The scan is the same too:
//! the slots, their halves, where the first starts, and when VCC counts. This
//! is what it has of its own:
//!
//! - The pins. SEG36 to SEG39 are COM4 to COM7, in this order.
//! - Two waves, by COMSEG_DRV_TYPE. RM draws neither, so they are those of the
//!   PY32T090 Reference Manual V0.3 figures 17-2 and 17-3. In type A each half
//!   of a slot is followed by its inverse. In type B the first halves of all
//!   the COMs come first, and then the inverse of them all.
//! - 1/4 bias. A COM that waits has a quarter of VLCD (figure 16-3), and a dark
//!   SEG a half.
// TODO: measure on hardware: the dark SEG at 1/4 bias, which no figure shows.
//! - A display RAM of two buffers (section 16.3.7). LCD_RAMx is the first. UDR
//!   has it copied to the second, which is the one that shows, at the start of
//!   the next frame. That clears UDR and sets UDD. A write of an LCD_RAMx
//!   meanwhile does nothing, which is a finding. Without EN, UDR stays set
//!   until the first frame.
//! - SOF, which rises at the start of every frame, and BKF, which rises at the
//!   end of every BLINKCNT + 1 frames. Another BLINKCNT counts from the next
//!   frame on. A second change in the same frame, or within 5 LSC without EN,
//!   does nothing (section 16.6.2), which is a finding.
//! - The frame that runs goes to its end after EN is cleared. ENS falls then.
//! - The divider has a low resistance at the start of each half of a slot, for
//!   the time that FCCTL gives, and a high one after that.
// TODO: measure on hardware: the resistance of each voltage. PY32L090 Datasheet
// V1.4 table 5-44 has one number for either divider, of which the model takes a
// quarter for every pin.
//!
//! An enabled pin carries its voltage in analog mode only (section 16.3.1).
//! Firmware that enables one in another mode gets a fault. Those that
//! LCD_POEN0 and LCD_POEN1 enable after reset do not. Px_ANA2EN does not count:
//! section 8.1.14 has it clear for these pins, and Puya's example LCD_Display
//! sets it.
//!
//! The display goes on in every Stop mode (RM table 5-3). Standby mode resets
//! the controller.
//!
//! Not modelled, and a fault:
//!
//! - external resistors and capacitors, BSEL 01 and 10
//! - DEAD. The text has it change nothing in the frame rate, and figures 16-2
//!   and 16-3 add it to the frame. Figure 16-2 also has type B's wave for type
//!   A.
//! - BLINKEN. RM does not say when the display is dark.
//! - CONTRAST with 1/4 bias, for which RM has no voltages, and in a static
//!   display, which section 16.5.1 excludes
//! - 1/6 and 1/8 duty with 1/2 bias, as on the PY32F040
//! - reserved values of BSEL, DUTY and BIAS
//! - EN with the oscillator of the LSC off, and EN set again before ENS fell
//! - with ENS set: a COM enabled that DUTY does not have, a change of what is
//!   write-protected, and stopping the controller's clock
//! - Stop mode with an interrupt enabled. By table 5-3 it does not wake the
//!   chip.
//! - reserved bits, and accesses narrower than a word
//!
//! The reserved bits of LCD_CR may be written as they read after reset, or as
//! 0. Those of LCD_POEN1 are ignored, as Puya's example sets them.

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

use super::{SEGS, VLCD, coms, dot_of, ram, refused};
use crate::kernel::Kernel;

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const CSR: u32 = 0x04;
    pub const INTCLR: u32 = 0x08;
    pub const POEN0: u32 = 0x0C;
    pub const POEN1: u32 = 0x10;
    pub const RAM0: u32 = 0x14;
}

// LCD_CR, section 16.6.1.
pub const EN: u32 = 1 << 0;
pub const LCDCLK: u32 = 0b11 << 1;
pub const BIAS: u32 = 0b11 << 4;
pub const BIAS_QUARTER: u32 = 0b00 << 4;
pub const BIAS_HALF: u32 = 0b01 << 4;
pub const BIAS_THIRD: u32 = 0b10 << 4;
pub const DUTY: u32 = 0b111 << 6;
pub const BSEL: u32 = 0b11 << 9;
pub const CONTRAST: u32 = 0xF << 12;
/// Wave type B, and type A without it.
pub const COMSEG_DRV_TYPE: u32 = 1 << 20;
pub const FCCTL: u32 = 0b111 << 21;
pub const DEAD: u32 = 0b111 << 24;
const CR_BITS: u32 = DEAD | FCCTL | COMSEG_DRV_TYPE | CONTRAST | BSEL | DUTY | BIAS | LCDCLK | EN;

// LCD_CSR, section 16.6.2. The flags have the same places in LCD_INTCLR.
pub const BLINKCNT: u32 = 0x3F;
pub const BLINKEN: u32 = 1 << 6;
pub const SWCAP_DRV_NUM: u32 = 0b111 << 7;
pub const MODE: u32 = 1 << 10;
pub const BKFIE: u32 = 1 << 12;
pub const SOFIE: u32 = 1 << 13;
pub const UDDIE: u32 = 1 << 14;
pub const UDR: u32 = 1 << 15;
pub const BKF: u32 = 1 << 16;
pub const SOF: u32 = 1 << 17;
pub const UDD: u32 = 1 << 18;
pub const ENS: u32 = 1 << 19;
const FLAGS: u32 = BKF | SOF | UDD;
/// From an interrupt's enable to its flag.
const IE_TO_FLAG: u32 = 4;

/// The bits that LCD_POEN1 has, section 16.6.5.
const POEN1_BITS: u32 = 0xFFF;

const CR_RESET: u32 = 0xA086_00C2;
const CSR_RESET: u32 = 0b001 << 7;
const POEN_RESET: [u32; 2] = [0x3FFF, 0xFF0];

/// The registers, with the reset values of section 16.6.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(CR_RESET) },
    ModelledRegister { name: "CSR", offset: reg::CSR, reset: Some(CSR_RESET) },
    ModelledRegister { name: "INTCLR", offset: reg::INTCLR, reset: Some(0) },
    ModelledRegister { name: "POEN0", offset: reg::POEN0, reset: Some(POEN_RESET[0]) },
    ModelledRegister { name: "POEN1", offset: reg::POEN1, reset: Some(POEN_RESET[1]) },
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

/// The pins of SEG0 to SEG39 and then of COM0 to COM3: PY32L090 Datasheet V1.4
/// table 3-2. SEG36 to SEG39 are COM4 to COM7 as well.
const PINS: [(char, usize); 44] = [
    ('B', 5),
    ('B', 6),
    ('B', 7),
    ('B', 8),
    ('B', 9),
    ('B', 10),
    ('B', 11),
    ('B', 12),
    ('B', 13),
    ('B', 14),
    ('B', 15),
    ('C', 0),
    ('C', 1),
    ('C', 2),
    ('C', 3),
    ('C', 4),
    ('C', 5),
    ('C', 6),
    ('C', 7),
    ('C', 8),
    ('C', 9),
    ('C', 10),
    ('C', 11),
    ('C', 12),
    ('C', 13),
    ('C', 14),
    ('C', 15),
    ('D', 0),
    ('D', 1),
    ('D', 2),
    ('D', 3),
    ('D', 4),
    ('D', 5),
    ('D', 6),
    ('D', 7),
    ('D', 9),
    ('B', 1),
    ('B', 2),
    ('B', 3),
    ('B', 4),
    ('A', 13),
    ('A', 14),
    ('A', 15),
    ('B', 0),
];

/// The resistance of the divider in ohms, with fast charge and without: RH and
/// RL of PY32L090 Datasheet V1.4 table 5-44.
const DIVIDERS: [f64; 2] = [30_000.0, 6_200_000.0];

/// Add the LCD controller.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else {
        panic!("the LCD controller has one interrupt")
    };
    let pins = PINS.iter().map(|&(port, pin)| {
        let net = cx.shared.inputs[&port].pads[pin].net;
        DIVIDERS.map(|ohms| {
            let through = ohms / 4.0;
            let electrical = Electrical { low: through, high: through, ..Electrical::PLACEHOLDER };
            cx.sim.driver_add(net, electrical)
        })
    });
    let pins = pins.collect();
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        rails: cx.sim.rails(cx.sim.component()).expect("the chip has rails"),
        pins,
        cr: CR_RESET,
        csr: CSR_RESET,
        poen: POEN_RESET,
        poen_is_written: [false; 2],
        ram: [0; 16],
        display: [0; 16],
        blinkcnt: 0,
        blinkcnt_changed: None,
        risen: (0, 0),
        scan: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Go through the halves of the slots while ENS is set.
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

/// What goes on while ENS is set. Edges are those of the LSC.
#[derive(Clone, Copy)]
struct Scan {
    lsc: Kernel,
    /// The edge at which the first slot starts.
    from: u64,
    /// The edges of half a slot.
    half: u64,
    /// The half of a slot that shows, counted from the first.
    shown: Option<u64>,
    /// When the fast charge of that half ends.
    charged_at: Time,
    is_charging: bool,
    /// The frames that ended since BKF last rose.
    frames: u32,
}

/// The registers, and where the scan is.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    rails: Rails,
    /// For each of [`PINS`], a driver for each of [`DIVIDERS`].
    pins: Arc<[[DriverId; 2]]>,
    /// With the reserved bits as after reset.
    cr: u32,
    /// Without ENS, which [`Regs::scan`] has.
    csr: u32,
    poen: [u32; 2],
    poen_is_written: [bool; 2],
    /// The first buffer, LCD_RAMx.
    ram: [u32; 16],
    /// The second, LCD_DISPLAYx.
    display: [u32; 16],
    /// The BLINKCNT that the frame has.
    blinkcnt: u32,
    /// When BLINKCNT last changed, until the next frame.
    blinkcnt_changed: Option<Time>,
    /// The cycle at which flags last rose, and which. They request the
    /// interrupt from the next.
    risen: (u64, u32),
    scan: Option<Scan>,
}

/// The COM that pin `index` of [`PINS`] is with `coms` of them, if it is not a
/// SEG.
fn com_of(index: usize, coms: usize) -> Option<usize> {
    if index >= SEGS {
        return Some(index - SEGS);
    }
    let com = (index + 8).checked_sub(SEGS)?;
    (4..coms).contains(&com).then_some(com)
}

/// Whether `poen`, LCD_POEN0 and LCD_POEN1, enable pin `index` of [`PINS`].
fn is_enabled(index: usize, poen: [u32; 2]) -> bool {
    poen[index / 32] >> (index % 32) & 1 == 0
}

impl Regs {
    /// The voltage of pin `index` in half `half` of the scan, in twelfths of
    /// VLCD.
    fn twelfths(&self, index: usize, half: u64) -> i64 {
        let coms = coms(self.cr).expect("checked with EN");
        let half = (half % (2 * coms as u64)) as usize;
        let (turn, is_inverse) = if self.cr & COMSEG_DRV_TYPE != 0 {
            (half % coms, half >= coms)
        } else {
            (half / 2, !half.is_multiple_of(2))
        };
        let (com_waits, seg_dark) = match self.cr & BIAS {
            // With a single COM there is nothing between 0 V and VLCD.
            _ if coms == 1 => (0, 12),
            BIAS_HALF => (6, 12),
            BIAS_THIRD => (4, 8),
            _ => (3, 6),
        };
        let first = match com_of(index, coms) {
            Some(com) if com == turn => 12,
            Some(_) => com_waits,
            None if self.is_lit(turn, index) => 0,
            None => seg_dark,
        };
        if is_inverse { 12 - first } else { first }
    }

    /// The bit of the second buffer for a dot.
    fn is_lit(&self, com: usize, seg: usize) -> bool {
        let (word, bit) = dot_of(self.csr & MODE != 0, com, seg);
        self.display[word] >> bit & 1 != 0
    }

    /// VLCD in microvolts. Section 16.3.6.1.
    fn vlcd(&self, cx: &BusCx) -> Result<i64, PeripheralFault> {
        let Some(vcc) = cx.nets.voltage(self.rails.vcc, self.rails.gnd) else {
            return refused("the LCD controller with no voltage known for VCC");
        };
        let bias = usize::from(self.cr & BIAS == BIAS_HALF);
        let percent = VLCD[bias][((self.cr & CONTRAST) >> 12) as usize];
        Ok((vcc * 1e6).round() as i64 * percent / 100)
    }

    /// Drive the pins as the half that shows has them.
    fn show(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shown = self.scan.and_then(|scan| Some((scan.shown?, scan.is_charging)));
        let vlcd = if shown.is_some() { self.vlcd(cx)? } else { 0 };
        for (index, &[fast, slow]) in self.pins.iter().enumerate() {
            let mut drives = [Drive::HighZ; 2];
            if let Some((half, is_charging)) = shown
                && is_enabled(index, self.poen)
                && self.is_connected(index, cx)?
            {
                let uv = vlcd * self.twelfths(index, half) / 12;
                drives[usize::from(!is_charging)] = Drive::Voltage(Voltage::from_uv(uv));
            }
            cx.drive(fast, drives[0]);
            cx.drive(slow, drives[1]);
        }
        Ok(())
    }

    /// Whether the port connects the enabled pin `index` of [`PINS`]. Firmware
    /// that enabled it itself is wrong if not.
    fn is_connected(&self, index: usize, cx: &BusCx) -> Result<bool, PeripheralFault> {
        let (port, pin) = PINS[index];
        let is_analog = cx.shared::<Shared>().inputs[&port].analog >> pin & 1 != 0;
        if !is_analog && self.poen_is_written[index / 32] {
            return refused("an LCD pin enabled that is not in analog mode");
        }
        Ok(is_analog)
    }

    // ---- the scan ----

    /// Go on to the half of a slot that the cycle being processed is in. The
    /// next cycle at which something happens, if ENS is set.
    fn step(&mut self, cx: &mut BusCx) -> Option<u64> {
        let scan = self.scan?;
        let now = scan.lsc.now(cx).filter(|&now| now >= scan.from);
        let half = now.map(|now| (now - scan.from) / scan.half);
        if half != scan.shown {
            let halves = 2 * coms(self.cr).expect("checked with EN") as u64;
            let begun = |half: Option<u64>| half.map_or(0, |half| half / halves + 1);
            for frame in begun(scan.shown)..begun(half) {
                self.frame_start(frame == 0, cx);
            }
            self.half_start(half, cx);
        }
        let is_charging = self.scan.is_some_and(|scan| cx.time() < scan.charged_at);
        if let Some(scan) = &mut self.scan
            && (half != scan.shown || is_charging != scan.is_charging)
        {
            (scan.shown, scan.is_charging) = (half, is_charging);
            if let Err(fault) = self.show(cx) {
                cx.fault(fault);
            }
        }
        let request = (self.risen.0 == cx.cycle).then_some(cx.cycle + 1);
        let Some(scan) = self.scan else { return request };
        let next = scan.from + half.map_or(0, |half| (half + 1) * scan.half);
        let charged = is_charging.then(|| cx.clock.edge_at_or_after(scan.charged_at));
        let wakes = request.into_iter().chain(charged);
        Some(wakes.fold(scan.lsc.cycle_of(next, cx), u64::min))
    }

    /// Work out how long the fast charge of a half takes that starts in the
    /// cycle being processed: FCCTL, section 16.6.1.
    fn half_start(&mut self, half: Option<u64>, cx: &BusCx) {
        let lsc = self.lsc_period(cx);
        let Some(scan) = &mut self.scan else { return };
        let fraction = (self.cr & FCCTL) >> 21;
        let is_fast = half.is_some() && fraction != 0b111;
        let takes = if is_fast { (lsc * scan.half).as_ps() >> (fraction + 1) } else { 0 };
        scan.charged_at = cx.time() + Time::from_ps(takes);
    }

    /// Start a frame, or end the scan if EN is clear.
    fn frame_start(&mut self, is_first: bool, cx: &mut BusCx) {
        let Some(scan) = &mut self.scan else { return };
        let mut risen = 0;
        if !is_first {
            scan.frames += 1;
            if scan.frames > self.blinkcnt {
                scan.frames = 0;
                risen |= BKF;
            }
        }
        if self.cr & EN == 0 {
            self.stop(cx);
        } else {
            risen |= SOF;
            if self.blinkcnt_changed.take().is_some() {
                scan.frames = 0;
            }
            self.blinkcnt = self.csr & BLINKCNT;
            if self.csr & UDR != 0 {
                self.display = self.ram;
                self.csr &= !UDR;
                risen |= UDD;
            }
        }
        // A flag that is set already goes on requesting the interrupt.
        self.risen = (cx.cycle, risen & !self.csr);
        self.csr |= risen;
    }

    /// Let the pins go, and clear ENS.
    fn stop(&mut self, cx: &mut BusCx) {
        self.scan = None;
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.show(cx).expect("nothing shows");
    }

    /// The scan that EN starts in the cycle being processed.
    fn start(cr: u32, cx: &BusCx) -> Result<Scan, PeripheralFault> {
        let lsc = Regs::lsc(cx);
        if !lsc.is_running(cx) {
            return refused("the LCD controller with the oscillator of its clock LSC off");
        }
        Ok(Scan {
            lsc,
            from: lsc.after(1, cx),
            // 64 Hz to 512 Hz of a clock of 32.768 kHz.
            half: 256 >> ((cr & LCDCLK) >> 1),
            shown: None,
            charged_at: Time::ZERO,
            is_charging: false,
            frames: 0,
        })
    }

    /// The LSC, by RCC_BDCR's LSCSEL.
    fn lsc(cx: &BusCx) -> Kernel {
        if cx.shared::<Shared>().lsc_is_lse { Kernel::Lse } else { Kernel::Lsi }
    }

    fn lsc_period(&self, cx: &BusCx) -> Time {
        let shared = cx.shared::<Shared>();
        let hz = match (Regs::lsc(cx), &shared.lse) {
            (Kernel::Lse, Some(lse)) => lse.hz(),
            _ => shared.lsi.hz(),
        };
        Time::from_ps(1_000_000_000_000 / hz)
    }

    // ---- registers ----

    /// Refuse what the model does not cover while ENS is set.
    fn setup_check(cr: u32, poen: [u32; 2]) -> Result<(), PeripheralFault> {
        let Some(coms) = coms(cr) else { return refused("a reserved DUTY of LCD_CR") };
        match (cr & BSEL) >> 9 {
            0b00 => {}
            0b01 => {
                return refused("the LCD controller with external resistors (LCD_CR BSEL = 01)");
            }
            0b10 => {
                return refused("the LCD controller with external capacitors (LCD_CR BSEL = 10)");
            }
            _ => return refused("a reserved BSEL of LCD_CR"),
        }
        if cr & DEAD != 0 {
            return refused("a dead time between the frames (LCD_CR DEAD)");
        }
        match cr & BIAS {
            BIAS => return refused("a reserved BIAS of LCD_CR"),
            BIAS_HALF if coms > 4 => {
                return refused("the LCD controller at 1/6 or 1/8 duty with 1/2 bias");
            }
            bias if cr & CONTRAST != 0 && (coms == 1 || bias == BIAS_QUARTER) => {
                return refused("LCD_CR's CONTRAST with 1/4 bias or a static display");
            }
            _ => {}
        }
        let enabled = (0..PINS.len()).filter(|&index| is_enabled(index, poen));
        if enabled.filter_map(|index| com_of(index, coms)).any(|com| com >= coms) {
            return refused("a COM enabled in LCD_POEN1 that LCD_CR's DUTY does not have");
        }
        Ok(())
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CR_BITS & !CR_RESET != 0 {
            return refused("a reserved bit of LCD_CR");
        }
        let value = value & CR_BITS | CR_RESET & !CR_BITS;
        let changed = self.cr ^ value;
        if self.scan.is_some() {
            if changed & (COMSEG_DRV_TYPE | BIAS | BSEL | DUTY | LCDCLK | FCCTL) != 0 {
                return refused(
                    "a change of LCD_CR's COMSEG_DRV_TYPE, BIAS, BSEL, DUTY, LCDCLK or FCCTL \
                     while ENS is set",
                );
            }
            if changed & value & EN != 0 {
                return refused("setting LCD_CR's EN again before ENS is clear");
            }
        }
        if value & EN != 0 || self.scan.is_some() {
            Regs::setup_check(value, self.poen)?;
        }
        if changed & value & EN != 0 {
            self.scan = Some(Regs::start(value, cx)?);
            let hold = "stopping the clock of the LCD controller with LCD_CSR's ENS set";
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Unstoppable(hold));
        }
        self.cr = value;
        self.show(cx)
    }

    fn csr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // ENS and the flags are read-only.
        let value = value & !(ENS | FLAGS);
        let settings = BLINKCNT | BLINKEN | SWCAP_DRV_NUM | MODE | BKFIE | SOFIE | UDDIE;
        if value & !(settings | UDR) != 0 {
            return refused("a reserved bit of LCD_CSR");
        }
        if value & BLINKEN != 0 {
            return refused("the LCD controller's blinking (LCD_CSR BLINKEN)");
        }
        let changed = self.csr ^ value;
        if self.scan.is_some() && changed & (MODE | SWCAP_DRV_NUM) != 0 {
            return refused("a change of LCD_CSR's MODE or SWCAP_DRV_NUM while ENS is set");
        }
        let mut value = value;
        if changed & BLINKCNT != 0 {
            if self.blinkcnt_is_masked(cx) {
                let by = "a second change of LCD_CSR's BLINKCNT in a frame, or within 5 LSC";
                cx.report(Finding::busy(cx.time(), by));
                value = value & !BLINKCNT | self.csr & BLINKCNT;
            } else {
                self.blinkcnt_changed = Some(cx.time());
            }
        }
        // Only the hardware clears UDR.
        self.csr = self.csr & (FLAGS | UDR) | value;
        Ok(())
    }

    /// Whether a change of BLINKCNT does nothing, as it follows another.
    /// Section 16.6.2, notes 1 and 2.
    fn blinkcnt_is_masked(&self, cx: &BusCx) -> bool {
        let Some(changed) = self.blinkcnt_changed else { return false };
        self.scan.is_some() || cx.time() < changed + self.lsc_period(cx) * 5
    }

    fn poen_write(
        &mut self,
        which: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let mut poen = self.poen;
        poen[which] = value & [u32::MAX, POEN1_BITS][which];
        if self.scan.is_some() {
            Regs::setup_check(self.cr, poen)?;
        }
        self.poen = poen;
        self.poen_is_written[which] = true;
        self.show(cx)
    }

    fn ram_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if index >= 8 && value > 0xFF {
            return refused("a reserved bit of an LCD_RAMx");
        }
        if self.csr & UDR != 0 {
            let by = "a write of an LCD_RAMx while LCD_CSR's UDR is set, which does nothing";
            cx.report(Finding::busy(cx.time(), by));
        } else {
            self.ram[index] = value;
        }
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

/// The LCD_RAMx at `offset`, if there is one.
fn ram_at(offset: u32) -> Option<usize> {
    let index = (offset.checked_sub(reg::RAM0)? / 4) as usize;
    (offset.is_multiple_of(4) && index < 16).then_some(index)
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match self.check(addr, size, cx)? {
            reg::CR => self.cr,
            reg::CSR => self.csr | if self.scan.is_some() { ENS } else { 0 },
            reg::INTCLR => 0,
            reg::POEN0 => self.poen[0],
            reg::POEN1 => self.poen[1],
            offset => match ram_at(offset) {
                Some(index) => self.ram[index],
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
        match self.check(addr, size, cx)? {
            reg::CR => self.cr_write(value, cx),
            reg::CSR => self.csr_write(value, cx),
            reg::INTCLR if value & !FLAGS != 0 => refused("a reserved bit of LCD_INTCLR"),
            reg::INTCLR => {
                self.csr &= !value;
                Ok(())
            }
            reg::POEN0 => self.poen_write(0, value, cx),
            reg::POEN1 => self.poen_write(1, value, cx),
            offset => match ram_at(offset) {
                Some(index) => self.ram_write(index, value, cx),
                None => Err(self.names.no_model(offset)),
            },
        }
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let fresh = if self.risen.0 < cycle { 0 } else { self.risen.1 };
        let enabled = (self.csr & (BKFIE | SOFIE | UDDIE)) << IE_TO_FLAG;
        if self.csr & enabled & !fresh != 0 { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let stops = mode.is_some() && cx.shared::<Shared>().standby.is_none();
        let is_on = self.scan.is_some() || self.csr & FLAGS != 0;
        if stops && is_on && self.csr & (BKFIE | SOFIE | UDDIE) != 0 {
            return refused("Stop mode with an interrupt of the LCD controller on (LCD_CSR)");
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
