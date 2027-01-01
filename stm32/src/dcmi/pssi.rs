//! PSSI, the parallel synchronous slave interface of the STM32U5: RM0456 rev 7
//! chapter 42.
//!
//! It receives or sends 8 or 16 bits with each period of PDCK, which comes from
//! outside, through a FIFO of 32 bytes. DE says whether the sender has data,
//! and RDY whether the receiver takes them, each on its own pin, or both on
//! one. Without them, a full FIFO is an overrun and an empty one an underrun.
//!
//! Where the manual leaves something open, the model has:
//!
//! - RDY is active as soon as the PSSI is enabled to receive, and DE inactive
//!   as it is enabled to send. The data lines have an unknown level until the
//!   first data, and after an underrun.
//! - The FIFO changes at the edge of HCLK after that of PDCK.
//! - DMAEN may be cleared while the PSSI is enabled, as HAL_PSSI_Abort_DMA of
//!   ST's HAL does, though section 42.5.1 has it that only ENABLE may change.
// TODO: measure these on hardware.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, NetId};
use microsim_core::sim::{Time, first};

use super::lines::{Lines, Window};
use super::{Camera, Request, field, refused, undefined};
use crate::gate::{Gate, Hold};
use crate::late::{self, Delay};
use crate::u5::Line;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal, supply, u5,
};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SR: u32 = 0x04;
    pub const RIS: u32 = 0x08;
    pub const IER: u32 = 0x0C;
    pub const MIS: u32 = 0x10;
    pub const ICR: u32 = 0x14;
    pub const DR: u32 = 0x28;
}

// PSSI_CR, section 42.5.1.
pub const OUTEN: u32 = 1 << 31;
pub const DMAEN: u32 = 1 << 30;
pub const DERDYCFG: u32 = 0b111 << 18;
pub const ENABLE: u32 = 1 << 14;
pub const EDM: u32 = 0b11 << 10;
pub const RDYPOL: u32 = 1 << 8;
pub const DEPOL: u32 = 1 << 6;
pub const CKPOL: u32 = 1 << 5;
const CR_BITS: u32 = OUTEN | DMAEN | DERDYCFG | ENABLE | EDM | RDYPOL | DEPOL | CKPOL;

// PSSI_SR, section 42.5.2.
pub const RTT1B: u32 = 1 << 3;
pub const RTT4B: u32 = 1 << 2;

/// The one bit of PSSI_RIS and the registers like it.
pub const OVR: u32 = 1 << 1;

/// The bytes that the FIFO holds: section 42.2.
const FIFO: usize = 32;

const BY: &str = "a PSSI";

/// The signals of the model.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("D0", Direction::Both),
    ("D1", Direction::Both),
    ("D2", Direction::Both),
    ("D3", Direction::Both),
    ("D4", Direction::Both),
    ("D5", Direction::Both),
    ("D6", Direction::Both),
    ("D7", Direction::Both),
    ("D8", Direction::Both),
    ("D9", Direction::Both),
    ("D10", Direction::Both),
    ("D11", Direction::Both),
    ("D12", Direction::Both),
    ("D13", Direction::Both),
    ("D14", Direction::Both),
    ("D15", Direction::Both),
    ("PDCK", Direction::In),
    ("DE", Direction::Both),
    ("RDY", Direction::Both),
];

/// The registers the model has, for the description's tests.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(DMAEN) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "RIS", offset: reg::RIS, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "MIS", offset: reg::MIS, reset: Some(0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: None },
];

/// The pins, with what drives them through what delays them, and their inputs.
/// DE and RDY are in this order.
#[derive(Clone)]
struct Pins {
    pdck: NetId,
    data: [DriverId; 16],
    data_in: [NetId; 16],
    control: [DriverId; 2],
    control_in: [NetId; 2],
    /// Of the data, and of DE and RDY.
    delays: [late::Shared; 2],
}

impl Pins {
    fn add(name: &str, cx: &mut Context) -> Pins {
        let delays = [late::Shared::default(), late::Shared::default()];
        let mut pin = |pin: &str, delay: &late::Shared| {
            let signal = format!("{name}_{pin}");
            let (output, input) = (cx.signal(&signal), cx.signal(&input_signal(&signal)));
            (late::add(cx.sim, &signal, output, delay), input)
        };
        let data: [_; 16] = std::array::from_fn(|bit| pin(&format!("D{bit}"), &delays[0]));
        let control = ["DE", "RDY"].map(|name| pin(name, &delays[1]));
        Pins {
            pdck: cx.signal(&format!("{name}_PDCK")),
            data: data.map(|pin| pin.0),
            data_in: data.map(|pin| pin.1),
            control: control.map(|pin| pin.0),
            control_in: control.map(|pin| pin.1),
            delays,
        }
    }
}

/// Which of DE and RDY are on which pins, by their places in [`Pins`].
#[derive(Clone, Copy, Debug, Default)]
struct Control {
    de: Option<usize>,
    rdy: Option<usize>,
}

impl Control {
    /// DERDYCFG, section 42.5.1.
    fn of(cr: u32) -> Control {
        const DE: Option<usize> = Some(0);
        const RDY: Option<usize> = Some(1);
        let (de, rdy) = match field(cr, DERDYCFG) {
            0 => (None, None),
            1 => (None, RDY),
            2 => (DE, None),
            3 => (DE, RDY),
            4 => (RDY, RDY),
            5 => (None, DE),
            6 => (RDY, None),
            _ => (DE, DE),
        };
        Control { de, rdy }
    }
}

#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was told last.
    told: Hold,
    irq: u32,
    request: Request,
    pins: Pins,
    cr: u32,
    ris: u32,
    ier: u32,
    fifo: VecDeque<u8>,
    /// Whether RDY says that the PSSI receives, or DE that it sends.
    says: bool,
    /// Whether RDY said that the receiver takes what the PSSI sends.
    is_taken: bool,
}

/// Add a PSSI.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("a PSSI has an interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        told: Hold::Idle,
        irq,
        request: Request::add(cx),
        pins: Pins::add(name, cx),
        cr: DMAEN,
        ris: 0,
        ier: 0,
        fifo: VecDeque::new(),
        says: false,
        is_taken: false,
    };
    let last = description.base + description.size - 1;
    let model = Async::new(regs, behaviour).between_edges();
    cx.builder.peripheral(name, description.base, last, model);
}

// ---- the lines ----

/// The set-up and hold times of DS14216 rev 5 tables 123 and 124, and where
/// those of DS13086 rev 10, and tables 113 and 114 of DS13633 rev 3, differ.
const DATA: Window = Window { setup: Time::from_ns(2), hold: Time::from_ps(2_500) };
const DE: Window = Window { setup: Time::from_ns(1), hold: Time::from_ps(2_500) };
const DATA_U585: Window = Window { setup: Time::from_ns(2), hold: Time::from_ps(1_500) };
const DE_U585: Window = Window { setup: Time::from_ps(500), hold: Time::from_ns(2) };
const DE_U595: Window = Window { setup: Time::from_ns(1), hold: Time::from_ns(2) };
const RDY: Window = Window { setup: Time::ZERO, hold: Time::ZERO };

/// The fastest PDCK of the same, which is slower to send below 2.7 V.
pub(super) fn fastest(sends: bool, is_low: bool, line: Line) -> u64 {
    match (sends && is_low, line) {
        (false, _) => 64_000_000,
        (true, Line::U545) => 48_500_000,
        (true, Line::U585 | Line::U595) => 47_000_000,
    }
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Receive or send with PDCK while the PSSI is enabled.
async fn behaviour(cx: Cx<Regs>) {
    let pdck = cx.regs(|regs| regs.pins.pdck);
    loop {
        loop {
            let written = cx.written();
            if cx.regs(|regs| regs.is_enabled()) {
                break;
            }
            written.await;
        }
        let mut lines = Lines::new(cx, pdck, BY);
        let fastest = cx.access(Regs::start);
        loop {
            first([cx.changed(pdck), cx.written()]).await;
            if !cx.regs(|regs| regs.is_enabled()) {
                break;
            }
            let Some(high) = lines.edge(fastest) else { continue };
            let cr = cx.regs(|regs| regs.cr);
            // "Input pins are sampled on PSSI_PDCK falling edge" with CKPOL
            // clear, and "Output pins are driven on PSSI_PDCK rising edge".
            let samples = high == (cr & CKPOL != 0);
            match (cr & OUTEN != 0, samples) {
                (false, true) => receive(cx, &mut lines),
                (true, true) => ready_read(cx, &mut lines),
                (false, false) => cx.access(Regs::ready_say),
                (true, false) => cx.access(Regs::send),
            }
        }
        cx.access(|regs, bus| regs.pins_release(bus));
    }
}

/// Take what the data lines have, if DE and RDY have it so.
fn receive(cx: Cx<Regs>, lines: &mut Lines<Regs>) {
    let (pins, control, cr, says) =
        cx.regs(|regs| (regs.pins.clone(), Control::of(regs.cr), regs.cr, regs.says));
    let (data, de) = match lines.line {
        Line::U545 => (DATA, DE),
        Line::U585 => (DATA_U585, DE_U585),
        Line::U595 => (DATA_U585, DE_U595),
    };
    let is_valid =
        control.de.is_none_or(|pin| lines.read(pins.control_in[pin], de) == Some(cr & DEPOL != 0));
    if !is_valid || control.rdy.is_some() && !says {
        return;
    }
    let width = cx.regs(|regs| regs.width());
    let value = lines.bus_read(&pins.data_in[..8 * width], data);
    cx.access(|regs, bus| {
        if regs.fifo.len() + width > FIFO {
            // "In this case, the input data is lost."
            regs.ris |= OVR;
        } else {
            regs.fifo.extend(&value.to_le_bytes()[..width]);
        }
        regs.note(bus);
    });
}

/// See whether the receiver takes what the PSSI sends.
fn ready_read(cx: Cx<Regs>, lines: &mut Lines<Regs>) {
    let (pins, control, cr) = cx.regs(|regs| (regs.pins.clone(), Control::of(regs.cr), regs.cr));
    let is_taken = control
        .rdy
        .is_none_or(|pin| lines.read(pins.control_in[pin], RDY) == Some(cr & RDYPOL != 0));
    cx.regs(|regs| regs.is_taken = is_taken);
}

impl Regs {
    fn is_enabled(&self) -> bool {
        self.cr & ENABLE != 0
    }

    /// The bytes that it receives or sends with a period of PDCK.
    fn width(&self) -> usize {
        if self.cr & EDM == 0 { 1 } else { 2 }
    }

    /// ENABLE was set. Returns the fastest PDCK, in hertz.
    ///
    /// DS14216 rev 5 and DS13086 rev 10 tables 123 and 124, and DS13633 rev 3
    /// tables 113 and 114: tOV and tOH of the data, DE and RDY. The model takes
    /// the shorter times and the faster clock without a voltage.
    fn start(&mut self, cx: &mut BusCx) -> u64 {
        let is_low = matches!(supply::vdd(cx), Some(..2_700_000));
        let sends = self.cr & OUTEN != 0;
        let delay = |hold, valid| Delay { hold: Time::from_ps(hold), valid: Time::from_ps(valid) };
        self.pins.delays[0].set(delay(7_000, if is_low { 21_000 } else { 14_000 }));
        let line = u5::line(cx);
        let control = match (sends, line) {
            (true, Line::U545 | Line::U595) => 13_500,
            (false, Line::U545 | Line::U595) => 13_000,
            (true, Line::U585) => 12_500,
            (false, Line::U585) => 12_000,
        };
        self.pins.delays[1].set(delay(6_000, control));
        self.is_taken = true;
        if sends {
            self.say(false, cx);
            self.data_drive(None, cx);
        } else {
            self.say(true, cx);
        }
        fastest(sends, is_low, line)
    }

    /// Drive RDY, for a PSSI that receives, or DE.
    fn say(&mut self, is_active: bool, cx: &mut BusCx) {
        self.says = is_active;
        let control = Control::of(self.cr);
        let (pin, polarity) =
            if self.cr & OUTEN != 0 { (control.de, DEPOL) } else { (control.rdy, RDYPOL) };
        if let Some(pin) = pin {
            cx.pass_on(self.pins.control[pin], level(is_active == (self.cr & polarity != 0)));
        }
    }

    /// Drive the data lines, or have them at a level nobody knows.
    fn data_drive(&self, value: Option<u32>, cx: &mut BusCx) {
        for (bit, &driver) in self.pins.data[..8 * self.width()].iter().enumerate() {
            let drive = value.map_or(Drive::Unknown, |value| level(value >> bit & 1 != 0));
            cx.pass_on(driver, drive);
        }
    }

    fn pins_release(&self, cx: &mut BusCx) {
        for &driver in self.pins.data.iter().chain(&self.pins.control) {
            cx.pass_on(driver, Drive::HighZ);
        }
    }

    /// Say whether there is room for what comes next, half a period after the
    /// last was taken.
    fn ready_say(&mut self, cx: &mut BusCx) {
        self.say(self.fifo.len() + self.width() <= FIFO, cx);
    }

    /// Put the next data out, unless the receiver has not taken the last.
    fn send(&mut self, cx: &mut BusCx) {
        if self.says && !self.is_taken {
            return;
        }
        let width = self.width();
        let has_data = self.fifo.len() >= width;
        if has_data {
            let bytes = self.fifo.drain(..width).enumerate();
            let value = bytes.fold(0, |value, (n, byte)| value | u32::from(byte) << (8 * n));
            self.data_drive(Some(value), cx);
        } else if Control::of(self.cr).de.is_none() {
            // "In this case, unpredictable data are output."
            self.ris |= OVR;
            self.data_drive(None, cx);
        }
        self.say(has_data, cx);
        self.note(cx);
    }

    // ---- the registers ----

    /// Whether a transfer of `bytes` between the FIFO and PSSI_DR is possible.
    fn has(&self, bytes: usize) -> bool {
        let count = if self.cr & OUTEN != 0 { FIFO - self.fifo.len() } else { self.fifo.len() };
        self.is_enabled() && count >= bytes
    }

    /// Act on what a write or PDCK has changed.
    fn note(&mut self, cx: &mut BusCx) {
        // "a DMA transfer is initiated when the FIFO is ready for a 32-bit
        // transfer".
        self.request.set(self.cr & DMAEN != 0 && self.has(4), cx);
        let is_on = self.is_enabled();
        Camera::change(cx, |camera| camera.pssi = is_on);
        let what = "stopping the clock of a PSSI that is enabled";
        let hold = if is_on { Hold::Unstoppable(what) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    fn cr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if value & !CR_BITS != 0 {
            return refused(RESERVED);
        }
        if self.is_enabled() && (self.cr ^ value) & !(ENABLE | DMAEN) != 0 {
            return undefined("a change of PSSI_CR with ENABLE set");
        }
        self.cr = value;
        if value & ENABLE == 0 {
            // "The contents of the FIFO are flushed when ENABLE is cleared".
            self.fifo.clear();
            return Ok(());
        }
        if !matches!(field(value, EDM), 0 | 3) {
            return undefined("a reserved data width of a PSSI (PSSI_CR EDM)");
        }
        if matches!(field(value, DERDYCFG), 4 | 7) && value & (DEPOL | RDYPOL) != DEPOL | RDYPOL {
            return undefined("DE and RDY of a PSSI on one pin without DEPOL and RDYPOL (PSSI_CR)");
        }
        if cx.shared::<Shared>().u5.camera.requests {
            return refused(
                "enabling a PSSI while the DCMI requests the interrupt that they share",
            );
        }
        Ok(())
    }

    fn offset(&self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("a PSSI with its clock disabled in RCC");
        }
        // Chapter 42: see the DCMI.
        if cx.shared::<Shared>().u5.camera.dcmi {
            return undefined("an access to the PSSI while the DCMI is enabled");
        }
        Ok(addr - self.base)
    }

    /// Check an access to PSSI_DR, and return its bytes: section 42.5.7.
    fn data_check(&self, offset: u32, size: Size, writes: bool) -> Result<usize, PeripheralFault> {
        let bytes = match size {
            Size::Byte => 1,
            Size::Half => 2,
            Size::Word => 4,
        };
        if !self.is_enabled() {
            return refused("an access to PSSI_DR with ENABLE clear, which is a bus error,");
        }
        if writes != (self.cr & OUTEN != 0) {
            return refused(
                "a read of PSSI_DR with OUTEN set, or a write with it clear, which is a bus error,",
            );
        }
        if offset != reg::DR || bytes < self.width() {
            return refused(
                "an access to PSSI_DR without its lowest byte, or to a byte with EDM set, which \
                 is a bus error,",
            );
        }
        Ok(bytes)
    }
}

const RESERVED: &str = "setting a reserved bit in a PSSI register";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, cx)?;
        if (reg::DR..reg::DR + 4).contains(&offset) {
            let bytes = self.data_check(offset, size, false)?;
            // "the invalid bytes return zeros".
            let count = bytes.min(self.fifo.len());
            let bytes = self.fifo.drain(..count).enumerate();
            let value = bytes.fold(0, |value, (n, byte)| value | u32::from(byte) << (8 * n));
            self.note(cx);
            return Ok(value);
        }
        if size != Size::Word {
            return refused("a read of a register of a PSSI but PSSI_DR that is not of a word");
        }
        Ok(match offset {
            reg::CR => self.cr,
            reg::SR => {
                let bit = |bytes, bit| if self.has(bytes) { bit } else { 0 };
                bit(1, RTT1B) | bit(4, RTT4B)
            }
            reg::RIS => self.ris,
            reg::IER => self.ier,
            reg::MIS => self.ris & self.ier,
            reg::ICR => 0,
            _ => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr, cx)?;
        let is_data = (reg::DR..reg::DR + 4).contains(&offset);
        if !is_data && size != Size::Word {
            return refused(
                "a write to a register of a PSSI but PSSI_DR that is not of a word, which is a \
                 bus error,",
            );
        }
        match offset {
            _ if is_data => {
                let bytes = self.data_check(offset, size, true)?;
                if !self.has(bytes) {
                    return undefined("a write to PSSI_DR without room in the FIFO");
                }
                self.fifo.extend(&value.to_le_bytes()[..bytes]);
            }
            reg::CR => self.cr_write(value, cx)?,
            reg::IER | reg::ICR if value & !OVR != 0 => return refused(RESERVED),
            reg::IER => self.ier = value,
            reg::ICR => self.ris &= !value,
            // Read-only.
            reg::SR | reg::RIS | reg::MIS => {}
            _ => return Err(self.names.no_model(offset)),
        }
        self.note(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// Section 42.4: "When the PSSI ENABLE bit [...] is set to 1, these
    /// interrupts are triggered by the PSSI."
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.is_enabled() && self.ris & self.ier != 0) << self.irq
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.is_enabled() {
            return refused("Stop mode with a PSSI enabled");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        Camera::change(cx, |camera| camera.pssi = false);
        self.clone_from(initial);
        Ok(())
    }
}
