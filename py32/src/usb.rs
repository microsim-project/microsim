//! USB, the full-speed device of the PY32F071 and PY32F072: PY32F07X Reference
//! Manual V0.2 ("RM") chapter 34, and its Chinese version V0.7, which is newer.
//!
//! The two number the endpoints the other way round. V0.2 has endpoint 1 with
//! the FIFO of 512 bytes, at the highest place in USB_INTR and USB_INTRE, and
//! endpoint 5 at the lowest. V0.7, Puya's SVD and the driver in its firmware
//! package for the PY32F072 have endpoint n at the n-th place from endpoint
//! 0's, and V0.7 gives endpoint 5 the 512 bytes. The model follows those.
//!
//! The registers are bytes, packed into words. INDEX in USB_FRAME selects the
//! endpoint whose USB_INEPxCSR, USB_OUTEPxCSR and USB_OUTCOUNT are there.
//! [`control`] has endpoint 0, and [`pipe`] the others. Section 34.5 only has
//! reads of bytes. Puya's driver reads USB_OUTCOUNT as a half-word, so that and
//! the frame number can be read so too. A read of a byte of USB_INTR clears it:
//! the manuals do not say so, but Puya's driver relies on it.
//!
//! The peripheral, and its [`bus`] side, run on 48 MHz, which the PLL makes, in
//! an oscillator of their own. Puya's application note AN1033E V1.7 section 15:
//! "The USB 48MHz clock must be turned on first." So an access without it is a
//! fault, and so is signalling on the bus while the PLL is off. The device
//! hears the host with the PLL some percent from 48 MHz, so that the CTC can
//! trim it by the SOF. An answer has to be within 0.25% by USB 2.0 section
//! 7.1.11, and is a fault otherwise. The model then gives it at exactly 48 MHz.
//! While the bus is suspended, firmware may stop the PLL and the device's clock
//! in RCC, as an example of Puya's does to wake by EXTI. The device then stands
//! still, and hears of the host's resume signalling once it has its clock back.
//!
//! The pull-up on D+ is in the chip, by the PY32F071-E Datasheet V1.4 table
//! 5-42, and no register has a bit for it. The model attaches the device with
//! the first access after USBEN is set, and detaches it with USBRST.
//!
//! The PY32F071-E's and PY32F072-E's is the same. The PY32F07X-E Reference
//! Manual V0.2 numbers the endpoints as the PY32F07X's V0.2 does, and Puya's
//! SVD and driver for them as those for the PY32F072. Its section 34.4.2 asks
//! for the clock first.
//!
//! USB_CR's Update is set while ADD waits for the control transfer in progress
//! to end. Without one, ADD acts at once: Puya's driver writes it once the
//! status stage of SET_ADDRESS is over.
//!
//! Suspend Mode, and the suspend and resume interrupts, need Enable Suspend
//! (section 34.4.4). A reset of the bus resets the registers, but for Enable
//! Suspend and the interrupt enables, which are then all set but the suspend
//! interrupt's, which stays as it was (section 34.4.3).
//!
//! Resume in USB_CR wakes the host, with K on the bus for as long as it is set.
//! It is a fault unless the bus is suspended.
//!
//! The endpoints share the one DMA request that SYSCFG has for the USB device
//! (section 11.1.3). Section 34.4 does not say how. The model requests while
//! any endpoint does, so a channel of the DMA also hears the request of an
//! endpoint that it does not serve, and its access to the wrong FIFO is then a
//! fault.
//!
//! Not modelled, and a fault:
//!
//! - a packet with a bit stuffing error to an isochronous endpoint
//! - stopping the USB device's clock in RCC while it is attached and not
//!   suspended
//! - the USB SRAM at 0x4000_6000, which the manuals only name
// TODO: check on hardware: when the pull-up comes on (one of Puya's examples
// drives PB1 low to "Enable USB pull up", and the others do nothing), whether a
// reset of the bus clears Enable Suspend (the model: no, as section 34.4.3
// names ADD alone of USB_CR) or the suspend interrupt's enable (the model: no),
// whether it enables the SOF interrupt, which is off after a reset of the chip
// (the model: yes), whether USB_EP0CSR needs INDEX at 0 (the model: a fault
// otherwise), what a read of USB_INEPxCSR with INDEX at 0 gives, which Puya's
// driver makes (the model: 0), how the endpoints share the DMA request, and how
// far from 48 MHz the PLL can be for the device to hear the host.

use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_proto::usb::packet::DataPid;
use microsim_proto::usb::{Connection, Pins};
use microsim_stm32::dmamux::request_of;
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::rcc::calibration::PLL_CLOCK;

mod bus;
mod control;
mod pipe;
#[cfg(test)]
mod tests;

use control::Control;
use pipe::Pipe;

/// Offsets of the registers.
pub mod reg {
    pub const CR: u32 = 0x00;
    pub const INTR: u32 = 0x04;
    pub const INTRE: u32 = 0x08;
    pub const FRAME: u32 = 0x0C;
    pub const EP0CSR: u32 = 0x10;
    pub const INEPX_CSR: u32 = 0x14;
    pub const OUTEPX_CSR: u32 = 0x18;
    pub const OUTCOUNT: u32 = 0x1C;
    /// Endpoint 0's, with those of the others after it (section 34.5.9).
    pub const FIFO: u32 = 0x20;
}

// USB_CR (section 34.5.1). ADD is at bit 0.
pub const ISO_UPDATE: u32 = 1 << 15;
pub const RESET: u32 = 1 << 11;
pub const RESUME: u32 = 1 << 10;
pub const SUSPEND_MODE: u32 = 1 << 9;
pub const ENABLE_SUSPEND: u32 = 1 << 8;
pub const UPDATE: u32 = 1 << 7;

// USB_INTR, and the enables in USB_INTRE (sections 34.5.2 and 34.5.3).
// Endpoint n's are n places after endpoint 0's, or after bit 8 for OUT.
pub const EP0: u32 = 1 << 16;
pub const SOF: u32 = 1 << 3;
pub const RESET_INTERRUPT: u32 = 1 << 2;
pub const RESUME_INTERRUPT: u32 = 1 << 1;
pub const SUSPEND: u32 = 1 << 0;
const INTERRUPTS: u32 = 0x003F_3E0F;
/// Where USB_INTRE would have the enables of endpoints 6 and 7.
const NO_ENDPOINTS: u32 = 0b11 << 22 | 0b11 << 14;
const INTRE_RESET: u32 = 0x003F_3E06;

/// The registers, with the reset values of section 34.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "INTR", offset: reg::INTR, reset: Some(0) },
    ModelledRegister { name: "INTRE", offset: reg::INTRE, reset: Some(INTRE_RESET) },
    ModelledRegister { name: "FRAME", offset: reg::FRAME, reset: Some(0) },
    ModelledRegister { name: "EP0CSR", offset: reg::EP0CSR, reset: Some(0) },
    ModelledRegister { name: "INEPxCSR", offset: reg::INEPX_CSR, reset: Some(0) },
    ModelledRegister { name: "OUTEPxCSR", offset: reg::OUTEPX_CSR, reset: Some(0) },
    ModelledRegister { name: "OUTCOUNT", offset: reg::OUTCOUNT, reset: Some(0) },
];

/// The signal that rises with each SOF from the host, for the CTC.
pub(crate) const SOF_PULSE: &str = "USB_SOF";

/// The pads of D+ and D-: PY32F072 Datasheet V1.3 table 3-2 and PY32F071
/// Datasheet V0.8 table 3-2. They are additional functions, which the USB
/// device has whatever the mode of the ports.
const PADS: [&str; 2] = ["PA12", "PA11"];

/// The FIFOs' sizes in bytes, of endpoints 1 to 5: section 34.4 of V0.7.
const FIFOS: [usize; 5] = [64, 128, 128, 128, 512];

/// Section 34.4: "a fixed clock, which is defined by the USB standard as
/// 48MHz".
const CLOCK_HZ: u64 = 48_000_000;

/// The clock's edges in a millisecond.
const EDGES: u64 = CLOCK_HZ / 1000;

/// How far from that they may be for the device to answer: USB 2.0 section
/// 7.1.11.
const ANSWERS: Time = Time::from_ns(2500);

/// How far they may be for it to hear the host, so that the CTC can go by the
/// SOF to trim the HSI. A receiver finds its place again at each edge, which
/// bit stuffing has at least every seventh bit, so this is half a bit in seven.
const HEARS: Time = Time::from_ps(1_000_000_000 / 14);

/// The pull-up on D+ while the bus is idle, RPUUSB1: PY32F071-E Datasheet V1.4
/// table 5-42, its typical value. The other datasheets have none.
const PULL_UP: Electrical = Electrical { pull_up: 1200.0, ..Electrical::PLACEHOLDER };

const RESERVED: PeripheralFault =
    PeripheralFault::Unmodelled { what: "a reserved bit of a USB register" };
const EMPTY: &str = "a read past the received data in a USB FIFO";
const FULL: &str = "a write of a USB FIFO beyond the maximum packet size or without room";
const NOT_ZERO: &str = "USB_EP0CSR with INDEX at another endpoint";

/// What a device answers to the data of an OUT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum OutAnswer {
    /// ACK, and the data is taken.
    Take,
    /// ACK, and the data is dropped: the host sends it again as it did not see
    /// the last ACK (USB 2.0 section 8.6.3).
    Repeated,
    /// ACK, which ends the status stage of a control transfer.
    Status,
    Nak,
    Stall,
}

/// What it answers to an IN.
#[derive(Clone, Debug, PartialEq, Eq)]
enum InAnswer {
    Data(DataPid, Vec<u8>),
    /// DATA0, which the host does not acknowledge, of an isochronous endpoint.
    Once(Vec<u8>),
    Nak,
    Stall,
}

/// The PID of a data packet whose toggle is DATA1 if `toggle`.
fn pid(toggle: bool) -> DataPid {
    if toggle { DataPid::Data1 } else { DataPid::Data0 }
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// What the device is wired to.
#[derive(Clone, Copy)]
struct Wires {
    pins: Pins,
    connection: Connection,
    pull_up: DriverId,
    /// The net of the PLL's clock.
    pll: NetId,
    /// The driver of [`SOF_PULSE`].
    sof: DriverId,
}

/// The registers, and what is behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wires: Wires,
    /// The place of its clock in [`Shared::own_clocks`].
    clock: usize,
    clock_runs: bool,
    attached: bool,
    /// ADD as it was written, and the address that the device answers to.
    add: u8,
    address: u8,
    enable_suspend: bool,
    iso_update: bool,
    /// USB_CR's Reset.
    in_reset: bool,
    /// USB_CR's Suspend Mode, and whether the bus is suspended, which a read of
    /// USB_INTR does not end.
    suspend_mode: bool,
    suspended: bool,
    /// USB_CR's Resume.
    resume: bool,
    intr: u32,
    intre: u32,
    index: u8,
    frame: u16,
    control: Control,
    pipes: [Pipe; 5],
    /// The driver of the DMA request, and what it last drove.
    request: DriverId,
    requested: Option<bool>,
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
}

/// Add the USB device.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("USB has one interrupt") };
    let [dp, dm] = PADS.map(|pad| cx.pin(pad));
    let pins = Pins { dp, dm };
    let wires = Wires {
        pins,
        connection: Connection::new(cx.sim, pins, "the USB device"),
        pull_up: cx.sim.driver_add(dp, PULL_UP),
        pll: cx.signal(PLL_CLOCK),
        sof: {
            let net = cx.signal(SOF_PULSE);
            // Nothing outside the chip loads the net.
            cx.sim.driver_add(net, Electrical::PLACEHOLDER)
        },
    };
    let now = cx.sim.now();
    cx.sim.nets_mut().drive(wires.sof, Drive::Low, now);
    let request = cx.signal(&request_of(name, ""));
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wires,
        clock: cx.own_clock(name, CLOCK_HZ),
        clock_runs: false,
        attached: false,
        add: 0,
        address: 0,
        enable_suspend: false,
        iso_update: false,
        in_reset: false,
        suspend_mode: false,
        suspended: false,
        resume: false,
        intr: 0,
        intre: INTRE_RESET,
        index: 0,
        frame: 0,
        control: Control::default(),
        pipes: FIFOS.map(Pipe::new),
        request: cx.sim.driver_add(request, Electrical::PLACEHOLDER),
        requested: None,
        interrupted_before: false,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, bus::behaviour));
}

impl Regs {
    // ---- the clock ----

    /// Start or stop its clock as the PLL gives it one, or say what is wrong
    /// with that.
    fn clock_follow(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        let now = cx.time();
        let first = self.pll_edge(cx, HEARS);
        if first.is_ok() != self.clock_runs {
            let domain = cx.shared::<Shared>().own_clocks[self.clock];
            match first {
                Ok(first) => {
                    let first = first.max(now + Time::from_ps(1));
                    let source = OscillatorSource::Own { hz: CLOCK_HZ, first };
                    cx.oscillator_switch(domain, source);
                }
                Err(_) => cx.oscillator_stop(domain),
            }
            self.clock_runs = first.is_ok();
        }
        first.map(|_| ())
    }

    /// The next edge of the PLL's clock, if its edges in a millisecond are
    /// within `tolerance` of that.
    fn pll_edge(&self, cx: &BusCx, tolerance: Time) -> Result<Time, &'static str> {
        let now = cx.time();
        let (_, wave) = cx.nets.wave_at(self.wires.pll, now);
        let edges = wave.edges_to(Level::High);
        let edge = |n| edges.and_then(|edges| edges.nth_after(now, n));
        let (Some(first), Some(last)) = (edge(1), edge(1 + EDGES)) else {
            return Err("the USB device without the PLL's clock");
        };
        let millisecond = Time::from_ms(1);
        if last - first > millisecond + tolerance || last - first + tolerance < millisecond {
            return Err("the USB device with the PLL not at 48 MHz");
        }
        Ok(first)
    }

    /// Attach the device, unless it is.
    fn attach(&mut self, cx: &mut BusCx) {
        if !self.attached {
            self.attached = true;
            cx.drive(self.wires.pull_up, Drive::PullUp);
        }
        self.hold(cx);
    }

    /// Say whether RCC may stop its clock.
    fn hold(&self, cx: &mut BusCx) {
        let holds = self.attached && !self.suspended;
        if cx.shared::<Shared>().gates.is_held(self.gate) != holds {
            let hold = match holds {
                true => Hold::Unstoppable("stopping the clock of a USB device that is attached"),
                false => Hold::Idle,
            };
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    /// Request DMA, or no longer.
    fn dma_request(&mut self, cx: &mut BusCx) {
        let requests = self.pipes.iter().any(Pipe::requests_dma);
        if self.requested != Some(requests) {
            self.requested = Some(requests);
            cx.drive(self.request, if requests { Drive::High } else { Drive::Low });
        }
    }

    // ---- the bus ----

    fn pipe(&mut self, n: usize) -> Option<&mut Pipe> {
        self.pipes.get_mut(n.checked_sub(1)?)
    }

    /// The host has reset the bus: section 34.4.3.
    fn bus_reset(&mut self) {
        (self.add, self.address, self.index) = (0, 0, 0);
        (self.suspend_mode, self.suspended, self.resume) = (false, false, false);
        self.control = Control::default();
        self.pipes = FIFOS.map(Pipe::new);
        self.pipes_update();
        self.in_reset = true;
        self.intr = RESET_INTERRUPT;
        // "Enable all interrupts except suspend". It leaves that one alone, as
        // Puya's driver enables it before the reset only.
        self.intre |= INTERRUPTS & !SUSPEND;
    }

    /// The bus has been idle for 3 ms: section 34.4.4.
    fn bus_idle(&mut self) {
        if self.enable_suspend {
            (self.suspend_mode, self.suspended) = (true, true);
            self.intr |= SUSPEND;
        }
    }

    /// The host has started to resume the bus.
    fn bus_resumes(&mut self) {
        self.suspend_mode = false;
        if std::mem::take(&mut self.suspended) {
            self.intr |= RESUME_INTERRUPT;
        }
    }

    /// Tell the endpoints of ISO Update.
    fn pipes_update(&mut self) {
        let iso_update = self.iso_update;
        self.pipes.iter_mut().for_each(|pipe| pipe.iso_update = iso_update);
    }

    fn start_of_frame(&mut self, frame: u16) {
        self.pipes.iter_mut().for_each(Pipe::start_of_frame);
        self.frame = frame;
        self.intr |= SOF;
    }

    // ---- the interrupt ----

    fn interrupts_now(&self) -> bool {
        self.intr & self.intre != 0
    }

    /// Change something at `cycle`, and take what the endpoints then ask for,
    /// keeping the interrupt request from before for that cycle: a flag
    /// requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if std::mem::take(&mut self.control.raised) {
            self.intr |= EP0;
        }
        for (n, pipe) in (1..).zip(&mut self.pipes) {
            let [is_in, is_out] = std::mem::take(&mut pipe.raised);
            self.intr |= u32::from(is_in) << (16 + n) | u32::from(is_out) << (8 + n);
        }
        if !self.control.is_busy() {
            self.address = self.add;
        }
        if self.interrupts_now() != before && self.changed_at != cycle {
            (self.interrupted_before, self.changed_at) = (before, cycle);
        }
        result
    }

    // ---- registers ----

    fn cr(&self) -> u32 {
        let flag = |set: bool, bit: u32| if set { bit } else { 0 };
        u32::from(self.add)
            | flag(self.add != self.address, UPDATE)
            | flag(self.enable_suspend, ENABLE_SUSPEND)
            | flag(self.suspend_mode, SUSPEND_MODE)
            | flag(self.resume, RESUME)
            | flag(self.in_reset, RESET)
            | flag(self.iso_update, ISO_UPDATE)
    }

    fn byte_read(&mut self, offset: u32) -> Result<u8, PeripheralFault> {
        let byte = offset as usize % 4;
        match offset & !3 {
            reg::CR => Ok(self.cr().to_le_bytes()[byte]),
            reg::INTR => {
                let value = self.intr.to_le_bytes()[byte];
                self.intr &= !(0xFF << (8 * byte));
                // "This bit is cleared when the interrupt register is read by
                // software" (section 34.5.1).
                self.suspend_mode &= byte != 0;
                Ok(value)
            }
            reg::INTRE => Ok(self.intre.to_le_bytes()[byte]),
            reg::FRAME => match byte {
                2 => Ok(self.index),
                _ => Ok(u32::from(self.frame).to_le_bytes()[byte]),
            },
            reg::EP0CSR if self.index != 0 => undefined(NOT_ZERO),
            reg::EP0CSR => match byte {
                0 => Ok(self.control.status()),
                1 => self.control.count(),
                _ => Ok(0),
            },
            reg::INEPX_CSR | reg::OUTEPX_CSR => {
                let is_in = offset & !3 == reg::INEPX_CSR;
                let Some(pipe) = self.pipe(self.index.into()) else { return Ok(0) };
                Ok(match (byte, is_in) {
                    (0, true) => pipe.in_settings(),
                    (1, true) => pipe.in_status(),
                    (2, true) => pipe.in_max(),
                    (0, false) => pipe.out_settings(),
                    (1, false) => pipe.out_status(),
                    (2, false) => pipe.out_max(),
                    _ => 0,
                })
            }
            reg::OUTCOUNT => {
                let count = match self.pipe(self.index.into()) {
                    Some(pipe) => pipe.count()?,
                    None => return undefined("USB_OUTCOUNT with INDEX at endpoint 0"),
                };
                Ok(u32::from(count).to_le_bytes()[byte])
            }
            _ => self.fifo(offset)?.pop(),
        }
    }

    fn byte_write(&mut self, offset: u32, value: u8) -> Result<(), PeripheralFault> {
        let byte = offset as usize % 4;
        let index = usize::from(self.index);
        match (offset & !3, byte) {
            // Update is the hardware's.
            (reg::CR, 0) => self.add = value & 0x7F,
            (reg::CR, 1) => self.write_power(u32::from(value) << 8)?,
            // Read-only.
            (reg::INTR, _) | (reg::FRAME, 0 | 1) | (reg::OUTCOUNT, _) => {}
            (reg::INTRE, _) => {
                let (mask, value) = (0xFF << (8 * byte), u32::from(value) << (8 * byte));
                // Endpoints 6 and 7 are not there to request an interrupt. The
                // Rust crate musb enables the interrupts of all seven.
                // TODO: measure on hardware: what the bits read.
                let value = value & !NO_ENDPOINTS;
                if value & !INTERRUPTS != 0 {
                    return Err(RESERVED);
                }
                self.intre = self.intre & !mask | value;
            }
            (reg::FRAME, 2) if value > 5 => {
                return undefined("INDEX of USB_FRAME at an endpoint that the USB device lacks");
            }
            (reg::FRAME, 2) => self.index = value,
            (reg::EP0CSR, 0 | 1) if index != 0 => return undefined(NOT_ZERO),
            (reg::EP0CSR, 0) => self.control.write(value)?,
            (reg::EP0CSR, 1) => control::count_write(value)?,
            (register @ (reg::INEPX_CSR | reg::OUTEPX_CSR), 0..3) => {
                let Some(pipe) = self.pipe(index) else {
                    return undefined("USB_INEPxCSR or USB_OUTEPxCSR with INDEX at endpoint 0");
                };
                match (byte, register == reg::INEPX_CSR) {
                    (0, true) => pipe.write_in_settings(value)?,
                    (1, true) => pipe.write_in_status(value)?,
                    (_, true) => pipe.write_in_max(value)?,
                    (0, false) => pipe.out_settings_write(value)?,
                    (1, false) => pipe.out_status_write(value),
                    (_, false) => pipe.out_max_write(value)?,
                }
            }
            (reg::CR..reg::FIFO, _) if value == 0 => {}
            (reg::CR..reg::FIFO, _) => return Err(RESERVED),
            _ => self.fifo(offset)?.push(value)?,
        }
        Ok(())
    }

    /// Write bits 8 to 15 of USB_CR.
    fn write_power(&mut self, value: u32) -> Result<(), PeripheralFault> {
        const BITS: u32 = ISO_UPDATE | RESET | RESUME | SUSPEND_MODE | ENABLE_SUSPEND;
        if value & !BITS != 0 {
            return Err(RESERVED);
        }
        let resume = value & RESUME != 0;
        if resume && !self.resume {
            if !self.suspended {
                return undefined("Resume of USB_CR while the bus is not suspended");
            }
            // Section 34.4.4: "no resume interrupts are generated".
            (self.suspend_mode, self.suspended) = (false, false);
        }
        self.resume = resume;
        self.enable_suspend = value & ENABLE_SUSPEND != 0;
        self.iso_update = value & ISO_UPDATE != 0;
        self.pipes_update();
        Ok(())
    }

    /// The FIFO at `offset`.
    fn fifo(&mut self, offset: u32) -> Result<&mut dyn Fifo, PeripheralFault> {
        match (offset - reg::FIFO) / 4 {
            0 => Ok(&mut self.control),
            n @ 1..6 => Ok(&mut self.pipes[n as usize - 1]),
            _ => Err(self.names.no_model(offset)),
        }
    }

    /// Check an access, and return its offset.
    fn access_check(&mut self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            let what = "USB with its clock disabled in RCC_APBENR1";
            return Err(PeripheralFault::Unmodelled { what });
        }
        self.clock_follow(cx).or_else(undefined)?;
        self.attach(cx);
        Ok(addr - self.base)
    }
}

/// A FIFO, which firmware reads and writes a byte at a time.
trait Fifo {
    fn pop(&mut self) -> Result<u8, PeripheralFault>;
    fn push(&mut self, byte: u8) -> Result<(), PeripheralFault>;
}

impl Fifo for Control {
    fn pop(&mut self) -> Result<u8, PeripheralFault> {
        Control::pop(self)
    }

    fn push(&mut self, byte: u8) -> Result<(), PeripheralFault> {
        Control::push(self, byte)
    }
}

impl Fifo for Pipe {
    fn pop(&mut self) -> Result<u8, PeripheralFault> {
        Pipe::pop(self)
    }

    fn push(&mut self, byte: u8) -> Result<(), PeripheralFault> {
        Pipe::push(self, byte)
    }
}

/// The bytes of a word in the order that a write of it acts: the endpoint's
/// settings and maximum packet size before what makes a packet ready.
const ORDER: [u32; 4] = [0, 2, 3, 1];
/// The bytes INMAXP and OUTMAXP of USB_INEPxCSR and USB_OUTEPxCSR.
const IN_MAXP: u32 = reg::INEPX_CSR + 2;
const OUT_MAXP: u32 = reg::OUTEPX_CSR + 2;

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, cx)?;
        let bytes = match (size, offset) {
            (Size::Byte, reg::FIFO..) if offset % 4 != 0 => {
                return undefined("a byte of USB_FIFO other than the first of a word");
            }
            (Size::Byte, _) => 1,
            (Size::Half, reg::FRAME | reg::OUTCOUNT) => 2,
            (Size::Word, reg::FIFO..) => 4,
            _ => return undefined("a read of more than a byte of a USB register"),
        };
        let value = self.noting(cx.cycle, |regs| {
            (0..bytes).try_fold(0, |value, byte| {
                Ok(value | u32::from(regs.byte_read(offset + byte)?) << (8 * byte))
            })
        });
        self.dma_request(cx);
        value
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.access_check(addr, cx)?;
        let order: &[u32] = match (size, offset) {
            (Size::Byte, reg::FIFO..) if offset % 4 != 0 => {
                return undefined("a byte of USB_FIFO other than the first of a word");
            }
            (Size::Byte, _) => &[0],
            (Size::Word, reg::FIFO..) => &[0, 1, 2, 3],
            (Size::Word, _) => &ORDER,
            // Section 34.5 has writes of a byte or a word only. The Rust crate
            // musb writes INMAXP and OUTMAXP so, with the reserved byte above.
            // TODO: measure on hardware what a half-word does elsewhere.
            (Size::Half, IN_MAXP | OUT_MAXP) => &[0, 1],
            (Size::Half, _) => return undefined("a half-word write of a USB register"),
        };
        self.noting(cx.cycle, |regs| {
            let mut bytes = order.iter();
            bytes.try_for_each(|&byte| regs.byte_write(offset + byte, (value >> (8 * byte)) as u8))
        })?;
        self.dma_request(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        let domain = cx.shared::<Shared>().own_clocks[self.clock];
        cx.oscillator_stop(domain);
        self.clone_from(initial);
        Ok(())
    }
}
