//! DCMI and PSSI, the camera interface and the parallel slave interface of the
//! STM32U5: RM0456 rev 7 chapters 41 and 42.
//!
//! They "use the same circuitry", so only one of them may be enabled, and the
//! registers of the other are a fault then. They also share their pins, their
//! clock enable, their interrupt and their DMA request. The PSSI is in
//! [`pssi`].
//!
//! The DCMI takes 8, 10, 12 or 14 bits at each active edge of PIXCLK, and packs
//! them into words in a FIFO of eight. Lines and frames come with HSYNC and
//! VSYNC, or with codes among the data: see `capture`. It has the snapshot and
//! the continuous mode, the crop window, the selection of frames, lines and
//! bytes, JPEG, the interrupts and the DMA request.
//!
//! Where the manual leaves something open or contradicts itself, the model
//! has:
//!
//! - HSYNC and VSYNC are read at the active edges of PIXCLK, as DS14216 rev 5
//!   table 122 gives their set-up and hold times to it. So their flags wait for
//!   PIXCLK, if the camera stops it. A pulse without such an edge is a finding.
//! - The flags and the FIFO change at the edge of HCLK after that of PIXCLK.
//! - CAPCNT is one less than the pixel clocks of a line, as the description of
//!   DCMI_CWSIZE has it, where section 41.3.8 has it as a multiple of 4. If the
//!   line is no whole number of words, that is a fault.
//! - The crop window, LSM and BSM all count from the start of the frame or the
//!   line, whatever the others leave out.
//! - In the snapshot mode, CAPTURE is cleared together with the end of the
//!   capture, so a crop window ends it before the frame does.
//! - Of the frames that FCRC selects from, the first after CAPTURE is one.
//! - With BSM at 10, OEBS selects the first or the second byte of four, and at
//!   11 the first or the second two.
//! - A frame start code starts a line too, and a frame end code ends one. A
//!   line start code may follow the former at once.
//! - After an error in the codes, the next frame starts after a frame end code,
//!   as it does after CAPTURE was set. CAPTURE stays set.
//! - A code that is none of the four is ignored, unless FEC is 0xFF.
//! - The DMA request lasts while the FIFO has a word, also once CAPTURE is
//!   clear, so that the end of a frame arrives.
//! - Clearing ENABLE empties the FIFO and clears CAPTURE, as it empties the
//!   PSSI's.
// TODO: measure these on hardware.
//!
//! Not modelled, and a fault: clearing ENABLE during a frame, a frame that is
//! no whole number of words, except a JPEG, and JPEG with BSM or LSM.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::gate::{Gate, Hold};
use crate::u5::Line;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared, dmamux,
};

mod capture;
mod lines;
pub mod pssi;

use capture::{CAPTURE, Capture, ENABLE, ESS, HSPOL, PCKPOL, VSPOL};
use lines::{Lines, Window};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SR: u32 = 0x04;
    pub const RIS: u32 = 0x08;
    pub const IER: u32 = 0x0C;
    pub const MIS: u32 = 0x10;
    pub const ICR: u32 = 0x14;
    pub const ESCR: u32 = 0x18;
    pub const ESUR: u32 = 0x1C;
    pub const CWSTRT: u32 = 0x20;
    pub const CWSIZE: u32 = 0x24;
    pub const DR: u32 = 0x28;
}

const CWSTRT_BITS: u32 = 0x1FFF_3FFF;
const CWSIZE_BITS: u32 = 0x3FFF_3FFF;

// DCMI_SR, section 41.5.2.
const FNE: u32 = 1 << 2;
const VSYNC: u32 = 1 << 1;
const HSYNC: u32 = 1 << 0;

const BY: &str = "a DCMI";
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The signals of the model.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("D0", Direction::In),
    ("D1", Direction::In),
    ("D2", Direction::In),
    ("D3", Direction::In),
    ("D4", Direction::In),
    ("D5", Direction::In),
    ("D6", Direction::In),
    ("D7", Direction::In),
    ("D8", Direction::In),
    ("D9", Direction::In),
    ("D10", Direction::In),
    ("D11", Direction::In),
    ("D12", Direction::In),
    ("D13", Direction::In),
    ("HSYNC", Direction::In),
    ("VSYNC", Direction::In),
    ("PIXCLK", Direction::In),
];

/// The registers the model has, for the description's tests.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: None },
    ModelledRegister { name: "RIS", offset: reg::RIS, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "MIS", offset: reg::MIS, reset: Some(0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "ESCR", offset: reg::ESCR, reset: Some(0) },
    ModelledRegister { name: "ESUR", offset: reg::ESUR, reset: Some(0) },
    ModelledRegister { name: "CWSTRT", offset: reg::CWSTRT, reset: Some(0) },
    ModelledRegister { name: "CWSIZE", offset: reg::CWSIZE, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: None },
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

/// What the DCMI and the PSSI tell each other, in [`crate::u5::State`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Camera {
    dcmi: bool,
    pssi: bool,
    /// The DCMI requests its interrupt.
    requests: bool,
}

impl Camera {
    /// Change what is shared, if `change` changes it.
    ///
    /// Borrowing what is shared to change it has other peripherals polled.
    fn change(cx: &mut BusCx, change: impl FnOnce(&mut Camera)) {
        let mut camera = cx.shared::<Shared>().u5.camera;
        change(&mut camera);
        if camera != cx.shared::<Shared>().u5.camera {
            cx.shared_mut::<Shared>().u5.camera = camera;
        }
    }
}

/// The DMA request that the two share. A weak low leaves it to the other one.
#[derive(Clone)]
struct Request {
    driver: DriverId,
    level: bool,
}

impl Request {
    fn add(cx: &mut Context) -> Request {
        let net = cx.signal(&dmamux::request_of("DCMI", ""));
        let driver = cx.sim.driver_add(net, INTERNAL);
        let now = cx.sim.now();
        cx.sim.nets_mut().drive(driver, Drive::PullDown, now);
        Request { driver, level: false }
    }

    fn set(&mut self, level: bool, cx: &mut BusCx) {
        if std::mem::replace(&mut self.level, level) != level {
            cx.drive(self.driver, if level { Drive::High } else { Drive::PullDown });
        }
    }
}

/// The nets of the pins.
#[derive(Clone)]
struct Pins {
    pixclk: NetId,
    hsync: NetId,
    vsync: NetId,
    data: [NetId; 14],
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
    ier: u32,
    capture: Capture,
}

/// Add a DCMI.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("a DCMI has an interrupt") };
    let mut pin = |pin: &str| cx.signal(&format!("{name}_{pin}"));
    let pins = Pins {
        pixclk: pin("PIXCLK"),
        hsync: pin("HSYNC"),
        vsync: pin("VSYNC"),
        data: std::array::from_fn(|bit| pin(&format!("D{bit}"))),
    };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        told: Hold::Idle,
        irq,
        request: Request::add(cx),
        pins,
        ier: 0,
        capture: Capture::default(),
    };
    let last = description.base + description.size - 1;
    let model = Async::new(regs, behaviour).between_edges();
    cx.builder.peripheral(name, description.base, last, model);
}

// ---- the lines ----

/// The set-up and hold times of DS14216 rev 5 table 122, and of the data in
/// DS13086 rev 10 table 122 and DS13633 rev 3 table 112.
const DATA: Window = Window { setup: Time::from_ps(2_500), hold: Time::from_ps(1_500) };
const DATA_U585: Window = Window { setup: Time::from_ns(2), hold: Time::from_ns(1) };
const DATA_U595: Window = Window { setup: Time::from_ps(2_500), hold: Time::from_ns(1) };
const SYNC: Window = Window { setup: Time::from_ns(2), hold: Time::from_ns(1) };
/// The fastest PIXCLK of the same.
const FASTEST: u64 = 64_000_000;

/// Read the pins at each active edge of PIXCLK while the DCMI is enabled.
async fn behaviour(cx: Cx<Regs>) {
    let pins = cx.regs(|regs| regs.pins.clone());
    loop {
        loop {
            let written = cx.written();
            if cx.regs(|regs| regs.is_enabled()) {
                break;
            }
            written.await;
        }
        let mut lines = Lines::new(cx, pins.pixclk, BY);
        let mut last = None;
        loop {
            first([cx.changed(pins.pixclk), cx.written()]).await;
            if !cx.regs(|regs| regs.is_enabled()) {
                break;
            }
            let Some(high) = lines.edge(FASTEST) else { continue };
            let cr = cx.regs(|regs| regs.capture.cr);
            if high != (cr & PCKPOL != 0) {
                continue;
            }
            let before = last.replace(lines.time());
            let result = if cr & ESS == 0 {
                with_sync(cx, &pins, &mut lines, before)
            } else {
                with_codes(cx, &pins, &mut lines)
            };
            if let Err(fault) = result {
                cx.fault(fault);
            }
        }
    }
}

/// Take what the pins have, with the lines and frames as HSYNC and VSYNC have
/// them. The edge before was at `last`.
fn with_sync(
    cx: Cx<Regs>,
    pins: &Pins,
    lines: &mut Lines<Regs>,
    last: Option<Time>,
) -> Result<(), PeripheralFault> {
    for net in [pins.vsync, pins.hsync] {
        lines.pulse_check(net, last);
    }
    let cr = cx.regs(|regs| regs.capture.cr);
    let mut is_active = |net, polarity| {
        let high = lines.read(net, SYNC).unwrap_or(false);
        high == (cr & polarity != 0)
    };
    let (vsync, hsync) = (is_active(pins.vsync, VSPOL), is_active(pins.hsync, HSPOL));
    cx.access(|regs, bus| {
        let result = regs.capture.sync(vsync, hsync);
        regs.note(bus);
        result
    })?;
    // "all the data received during DCMI_HSYNC/DCMI_VSYNC active periods are
    // ignored" (section 41.3.6).
    if vsync || hsync {
        return Ok(());
    }
    // What nobody takes may be at any level.
    let value = if cx.regs(|regs| regs.capture.takes()) { data(cx, pins, lines) } else { 0 };
    cx.access(|regs, bus| {
        let result = regs.capture.datum(value);
        regs.note(bus);
        result
    })
}

/// Take a byte that may be one of a synchronisation code.
fn with_codes(cx: Cx<Regs>, pins: &Pins, lines: &mut Lines<Regs>) -> Result<(), PeripheralFault> {
    if !cx.regs(|regs| regs.capture.runs()) {
        return Ok(());
    }
    let value = data(cx, pins, lines);
    cx.access(|regs, bus| {
        let result = regs.capture.byte(value);
        regs.note(bus);
        result
    })
}

/// Read the data lines that EDM selects.
fn data(cx: Cx<Regs>, pins: &Pins, lines: &mut Lines<Regs>) -> u32 {
    let bits = cx.regs(|regs| regs.capture.bits());
    let window = match lines.line {
        Line::U545 => DATA,
        Line::U585 => DATA_U585,
        Line::U595 => DATA_U595,
    };
    lines.bus_read(&pins.data[..bits as usize], window)
}

// ---- the registers ----

impl Regs {
    fn is_enabled(&self) -> bool {
        self.capture.cr & ENABLE != 0
    }

    fn mis(&self) -> u32 {
        self.capture.flags & self.ier
    }

    /// Act on what a write or a pixel has changed.
    fn note(&mut self, cx: &mut BusCx) {
        self.request.set(!self.capture.fifo.is_empty(), cx);
        let (dcmi, requests) = (self.is_enabled(), self.mis() != 0);
        Camera::change(cx, |camera| (camera.dcmi, camera.requests) = (dcmi, requests));
        let what = "stopping the clock of a DCMI that is enabled";
        let hold = if dcmi { Hold::Unstoppable(what) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    fn offset(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("a DCMI with its clock disabled in RCC");
        }
        // "when using the PSSI, the DCMI registers cannot be accessed, and
        // vice-versa" (chapter 42).
        if cx.shared::<Shared>().u5.camera.pssi {
            return undefined("an access to the DCMI while the PSSI is enabled");
        }
        if size != Size::Word {
            return refused(
                "an access to a register of a DCMI that is not of a word, which is a bus error,",
            );
        }
        Ok(addr - self.base)
    }

    /// DCMI_SR. With hardware synchronisation, it "gives the state of the [...]
    /// pin with the correct programmed polarity".
    fn sr(&self, cx: &mut BusCx) -> u32 {
        let fne = if self.capture.fifo.is_empty() { 0 } else { FNE };
        if self.capture.cr & ESS != 0 {
            let bit = |is_set, bit| if is_set { bit } else { 0 };
            let [vsync, hsync] = self.capture.is_between();
            return fne | bit(vsync, VSYNC) | bit(hsync, HSYNC);
        }
        let time = cx.time();
        let pins = [(self.pins.vsync, VSPOL, VSYNC), (self.pins.hsync, HSPOL, HSYNC)];
        pins.iter().fold(fne, |sr, &(net, polarity, bit)| {
            let level = cx.nets.level(net);
            if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                cx.report(finding);
            }
            let is_active = level.bit() == Some(self.capture.cr & polarity != 0);
            if is_active { sr | bit } else { sr }
        })
    }

    /// Write one of the registers that configure a capture.
    fn setting_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let capture = &mut self.capture;
        let (register, bits) = match offset {
            reg::ESCR => (&mut capture.escr, u32::MAX),
            reg::ESUR => (&mut capture.esur, u32::MAX),
            reg::CWSTRT => (&mut capture.cwstrt, CWSTRT_BITS),
            _ => (&mut capture.cwsize, CWSIZE_BITS),
        };
        if value & !bits != 0 {
            return refused(RESERVED);
        }
        if *register != value && capture.cr & (CAPTURE | ENABLE) == CAPTURE | ENABLE {
            return undefined(WHILE_CAPTURING);
        }
        *register = value;
        Ok(())
    }
}

const RESERVED: &str = "setting a reserved bit in a DCMI register";
/// "all DCMI configuration registers must be programmed correctly before
/// enabling this bit" (section 41.5.1, CAPTURE).
const WHILE_CAPTURING: &str =
    "a change of the configuration of a DCMI while it captures (DCMI_CR CAPTURE)";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match self.offset(addr, size, cx)? {
            reg::CR => self.capture.cr,
            reg::SR => self.sr(cx),
            reg::RIS => self.capture.flags,
            reg::IER => self.ier,
            reg::MIS => self.mis(),
            reg::ICR => 0,
            reg::ESCR => self.capture.escr,
            reg::ESUR => self.capture.esur,
            reg::CWSTRT => self.capture.cwstrt,
            reg::CWSIZE => self.capture.cwsize,
            reg::DR => match self.capture.fifo.pop_front() {
                Some(word) => word,
                None => return undefined("a read of DCMI_DR with the FIFO empty"),
            },
            offset => return Err(self.names.no_model(offset)),
        };
        self.note(cx);
        Ok(value)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr, size, cx)?;
        match offset {
            reg::CR => self.capture.cr_write(value)?,
            reg::IER | reg::ICR if value & !capture::FLAGS != 0 => return refused(RESERVED),
            reg::IER => self.ier = value,
            reg::ICR => self.capture.flags &= !value,
            reg::ESCR | reg::ESUR | reg::CWSTRT | reg::CWSIZE => {
                self.setting_write(offset, value)?;
            }
            // Read-only.
            reg::SR | reg::RIS | reg::MIS | reg::DR => {}
            _ => return Err(self.names.no_model(offset)),
        }
        self.note(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.mis() != 0) << self.irq
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.is_enabled() {
            return refused("Stop mode with a DCMI enabled");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        Camera::change(cx, |camera| (camera.dcmi, camera.requests) = (false, false));
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
