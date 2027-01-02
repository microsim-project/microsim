//! The USB of the STM32U545, a full-speed device or a host: RM0456 rev 7
//! chapter 71.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the functions in `bus` take part in what happens on D+ and
//! D-, which are PA12 and PA11. `endpoint` has the endpoints and channels,
//! `memory` the packet memory, 0x400 above the registers, and `host` the port
//! and the frame scheduler of a host.
//!
//! The protocol runs on USB_ker_ck, in an oscillator of its own. RCC selects it
//! with ICLKSEL. The device hears the host with the clock some percent from
//! 48 MHz, so that the CRS can trim the HSI48 by the starts of the frames. An
//! answer has to be within 0.25% by USB 2.0 section 7.1.11, and is a fault
//! otherwise. The model then gives it at exactly 48 MHz. The registers and the
//! memory are on PCLK2, so they work without USB_ker_ck. Being attached without
//! it is a fault, as is signalling on the bus while it is off, unless the
//! device is suspended.
//!
//! DPPU_DPD in USB_BCDR attaches the device, with the pull-up on D+ in the
//! chip. It listens to the bus from then on, and while PDWN and USBRST in
//! USB_CNTR are clear. The transceiver has to have started, within tSTARTUP of
//! DS14216 rev 5 table 138. Section 71.5.2 asks firmware to wait that long
//! before it clears USBRST. ST's HAL does not, but attaches the device later.
//!
//! A reset by the host, or by USBRST, resets the address and the endpoints, but
//! for VTRX and VTTX. RST_DCON is set as it ends. The device then answers
//! nothing until firmware has cleared RST_DCON (section 71.6.1).
//!
//! A SETUP that finds STATRX at NAK is taken, by section 71.5.2, "Control
//! transfers in Device mode". Section 71.6.7 has the opposite, that "the USB
//! peripheral does not answer, simulating a receive error", under UTYPE. The
//! model follows the first, without which no host could start a control
//! transfer after the last.
// TODO: measure that on hardware.
//!
//! ESOF comes each millisecond without a SOF, and SUSP with the third, if
//! nothing was on the bus for 3 ms. SUSPEN suspends the device. SUSPRDY follows
//! and the clock may then stop, for Stop 0 or Stop 1 mode. Anything but idle on
//! the bus clears both, sets WKUP, and wakes the chip, with or without the
//! clock. L2RES drives resume signalling, after which the host takes over.
// TODO: measure on hardware: how late a SOF may be before ESOF (the model: 2 µs),
// how long SUSPRDY takes (3 cycles of USB_ker_ck), how long USB_SOF is high
// (500 ns), whether a device that only wakes itself by L2RES sets WKUP (yes),
// whether SUSP comes again while SUSPEN is clear (each three ESOFs), and what
// COUNTn_RX has after a packet that does not fit in an isochronous buffer (the
// size of the buffer).
//!
//! CTR on the reception of a packet comes "a little before the last USB SRAM
//! accesses have completed" (ES0587 rev 6 section 2.20.1). A read of the packet
//! or its length within 800 ns of it is a finding, and gives the new data.
//!
//! USB_SOF is high from the end of each SOF, for the CRS too, and USB_NOE is
//! low while the device drives the bus.
//!
//! # Host mode
//!
//! HOST in USB_CNTR makes it a host from when PDWN is clear, with DPPU_DPD for
//! the pull-downs in the chip. USBRST drives a reset of the bus and resets the
//! channels. The frames start a millisecond after its end, and only then may a
//! channel be enabled. A device gets its transactions at the speed that it
//! connected with. The clock has to be within 0.05% of 48 MHz by USB 2.0
//! section 7.1.11.
// TODO: measure on hardware: whether there are frames before the first reset
// (the model: no), and the number of the first (one more than FN has).
//!
//! A transaction that fails is tried again at once, until firmware disables the
//! channel. DATAx that the host already has is acknowledged and dropped.
//!
//! SUSPEN suspends the bus after the transaction on it. Anything but idle,
//! which the host's own L2RES brings too, clears it and sets WKUP. There are no
//! frames until firmware has set L2RES and cleared it again. Clearing SUSPEN
//! without that is a fault, as the manual has no answer to it.
//!
//! The manual has two meanings for DDISC. The model sets it when a device goes,
//! by the bit's name and that of its enable, and not when one comes.
// TODO: measure that on hardware.
//!
//! # What is left out
//!
//! The model has no use for PMAOVR, as the packet memory always keeps up. The
//! filter of 70 ns on the signals that wake a suspended device is left out.
//!
//! Not modelled, and a fault:
//!
//! - a low-speed device behind a hub, by LS_EP in USB_CHEPnR
//! - link power management, by USB_LPMCSR and L1RES
//! - battery charging detection, by USB_BCDR
//! - an isochronous packet of 512 bytes or more, for which THR512 is set as it
//!   goes
//! - stopping the USB's clock in RCC, and Stop 2 and Stop 3 mode, while it is
//!   attached
//! - PA11 or PA12 in analog mode while it is attached. DS14216 rev 5 table 28
//!   has both as alternate functions, which firmware selects.
// TODO: measure on hardware whether the USB takes the pads without it.

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::usb::Speed;

use crate::full_speed::host::PULL_DOWN;
use crate::full_speed::{FRAME, KernelClock, Phy, Request, output_add};
use crate::gate::{self, Gate, Hold};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared, crs,
};

mod bus;
mod endpoint;
mod host;
mod memory;
#[cfg(test)]
mod tests;

use endpoint::{DISABLED, Endpoint, Way};
use host::Host;
use memory::Memory;

pub mod reg {
    /// USB_CHEP0R, with those of the endpoints 1 to 7 after it.
    pub const CHEP0R: u32 = 0x00;
    pub const CNTR: u32 = 0x40;
    pub const ISTR: u32 = 0x44;
    pub const FNR: u32 = 0x48;
    pub const DADDR: u32 = 0x4C;
    pub const LPMCSR: u32 = 0x54;
    pub const BCDR: u32 = 0x58;
    /// The packet memory.
    pub const SRAM: u32 = 0x400;
}

// USB_CNTR, section 71.6.1.
pub const HOST: u32 = 1 << 31;
pub const L1RES: u32 = 1 << 5;
pub const L2RES: u32 = 1 << 4;
pub const SUSPEN: u32 = 1 << 3;
pub const SUSPRDY: u32 = 1 << 2;
pub const PDWN: u32 = 1 << 1;
pub const USBRST: u32 = 1 << 0;

// USB_ISTR, section 71.6.2. The first ones have their enables in USB_CNTR at
// the same places.
pub const DDISC: u32 = 1 << 17;
pub const THR512: u32 = 1 << 16;
pub const CTR: u32 = 1 << 15;
pub const PMAOVR: u32 = 1 << 14;
pub const ERR: u32 = 1 << 13;
pub const WKUP: u32 = 1 << 12;
pub const SUSP: u32 = 1 << 11;
pub const RST_DCON: u32 = 1 << 10;
pub const SOF: u32 = 1 << 9;
pub const ESOF: u32 = 1 << 8;
pub const L1REQ: u32 = 1 << 7;
pub const DIR: u32 = 1 << 4;
/// A device is connected, and is one of low speed. Both are read-only.
pub const DCON_STAT: u32 = 1 << 29;
pub const LS_DCON: u32 = 1 << 30;

/// The interrupts.
const FLAGS: u32 =
    DDISC | THR512 | CTR | PMAOVR | ERR | WKUP | SUSP | RST_DCON | SOF | ESOF | L1REQ;

// USB_FNR, section 71.6.3.
pub const RXDP: u32 = 1 << 15;
pub const RXDM: u32 = 1 << 14;
pub const LCK: u32 = 1 << 13;
pub const LSOF: u32 = 0b11 << 11;

// USB_DADDR, section 71.6.4. ADD is at bit 0.
pub const EF: u32 = 1 << 7;

/// The pull-up of a device and the pull-downs of a host in USB_BCDR, section
/// 71.6.6.
pub const DPPU_DPD: u32 = 1 << 15;
/// The bits there that set off the detection of a battery charger.
const DETECTION: u32 = 0b1111;

const CNTR_RESET: u32 = PDWN | USBRST;

/// The registers, with the reset values of section 71.6. The number of the
/// frame is undefined after reset, and the lines' states are theirs.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CHEP0R", offset: reg::CHEP0R, reset: Some(0) },
    ModelledRegister { name: "CHEP1R", offset: reg::CHEP0R + 4, reset: Some(0) },
    ModelledRegister { name: "CHEP2R", offset: reg::CHEP0R + 8, reset: Some(0) },
    ModelledRegister { name: "CHEP3R", offset: reg::CHEP0R + 12, reset: Some(0) },
    ModelledRegister { name: "CHEP4R", offset: reg::CHEP0R + 16, reset: Some(0) },
    ModelledRegister { name: "CHEP5R", offset: reg::CHEP0R + 20, reset: Some(0) },
    ModelledRegister { name: "CHEP6R", offset: reg::CHEP0R + 24, reset: Some(0) },
    ModelledRegister { name: "CHEP7R", offset: reg::CHEP0R + 28, reset: Some(0) },
    ModelledRegister { name: "CNTR", offset: reg::CNTR, reset: Some(CNTR_RESET) },
    ModelledRegister { name: "ISTR", offset: reg::ISTR, reset: Some(0) },
    ModelledRegister { name: "FNR", offset: reg::FNR, reset: None },
    ModelledRegister { name: "DADDR", offset: reg::DADDR, reset: Some(0) },
    ModelledRegister { name: "LPMCSR", offset: reg::LPMCSR, reset: Some(0) },
    ModelledRegister { name: "BCDR", offset: reg::BCDR, reset: Some(0) },
];

/// Its signals on the pins, but for D+ and D-, which it has directly.
pub const SIGNALS: &[(&str, Direction)] = &[("SOF", Direction::Out), ("NOE", Direction::Out)];

/// The places of D+ and D- in port A, DS14216 rev 5 table 27.
const PINS: u16 = 0b11 << 11;

/// The transceiver's start-up time, DS14216 rev 5 table 138.
const START_UP: Time = Time::from_us(1);

/// Section 71.5.2: "the APB2 clock must have a minimum frequency of 12 MHz".
const LEAST_PCLK2: u64 = 12_000_000;

/// The cycles from SUSPEN to SUSPRDY, "few" by section 71.6.1.
const SUSPENDS: u64 = 3;

/// How late a SOF may be, a millisecond after the last.
const LATE: Time = Time::from_us(2);

const RESERVED: &str = "a reserved bit or value of a USB register";

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// What the USB is wired to.
#[derive(Clone, Copy)]
struct Wires {
    phy: Phy,
    pull_downs: [DriverId; 2],
    /// USB_SOF and its driver.
    sof: (NetId, DriverId),
}

/// What drives the pulls, and who talks on the bus.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Attachment {
    /// The transceiver is on, as a host or as a device that is attached.
    is_attached: bool,
    /// It listens as a device.
    listens: bool,
    pulls_up: bool,
    pulls_down: bool,
}

/// The frame timer.
#[derive(Clone, Copy, Debug, Default)]
struct Frames {
    /// When a SOF is missed next, while the timer runs.
    due: Option<Time>,
    number: u16,
    /// USB_FNR's LSOF.
    lost: u32,
    /// The SOFs in sequence, up to the two that lock the timer.
    received: u32,
    /// When there was last something on the bus, or a SUSP.
    heard: Time,
    /// The device has been woken, and has heard no packet since.
    is_resuming: bool,
}

/// The registers, and what is behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wires: Wires,
    clock: KernelClock,
    cntr: u32,
    istr: u32,
    daddr: u32,
    bcdr: u32,
    endpoints: [Endpoint; 8],
    memory: Memory,
    /// [`Shared::pram_losses`] as it saw it last.
    losses: u32,
    /// When the transceiver has started, after PDWN was cleared.
    starts: Time,
    /// The cycle at which SUSPEN took effect.
    suspended_at: Option<u64>,
    /// The USB was suspended, and has had no clock since it no longer is.
    sleeps: bool,
    /// The device was suspended, and has heard nothing since: L2RES may wake
    /// the host.
    may_wake: bool,
    frames: Frames,
    host: Host,
    request: Request,
}

/// Add the USB.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the USB has one interrupt") };
    let sof = output_add(crs::SOF, Drive::Low, cx);
    let phy = Phy::add("USB_NOE", cx);
    let pull_downs = [phy.pins.dp, phy.pins.dm].map(|net| cx.sim.driver_add(net, PULL_DOWN));
    let wires = Wires { phy, pull_downs, sof };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wires,
        clock: KernelClock::add(description, &phy, cx),
        cntr: CNTR_RESET,
        istr: 0,
        daddr: 0,
        bcdr: 0,
        endpoints: [Endpoint::default(); 8],
        memory: Memory::new(),
        losses: 0,
        starts: Time::ZERO,
        suspended_at: None,
        sleeps: false,
        may_wake: false,
        frames: Frames::default(),
        host: Host::default(),
        request: Request::default(),
    };
    let last = description.base + description.size - 1;
    let id = cx.builder.peripheral(name, description.base, last, Async::new(regs, bus::behaviour));
    let sram = description.base + reg::SRAM;
    cx.claim(id, sram, sram + memory::SIZE as u32 - 1);
}

impl Regs {
    // ---- the clock ----

    /// Start or stop its clock as RCC gives it one, or say what is wrong with
    /// that.
    fn clock_follow(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        let follows = self.clock.follow(&self.wires.phy, cx);
        self.sleeps &= !self.clock.runs || self.cntr & SUSPEN != 0;
        follows
    }

    // ---- the USB on the bus ----

    /// A device is on the bus by its pull-up, and a host by its transceiver,
    /// as the board may have the pull-downs.
    fn is_attached(&self) -> bool {
        let is_host = self.cntr & HOST != 0;
        self.cntr & PDWN == 0 && (is_host || self.bcdr & DPPU_DPD != 0)
    }

    /// Whether the transceiver of a device takes part in what happens on the
    /// bus.
    fn listens(&self) -> bool {
        self.is_attached() && self.cntr & (HOST | USBRST) == 0
    }

    fn attachment(&self) -> Attachment {
        let is_attached = self.is_attached();
        let is_host = self.cntr & HOST != 0;
        let pulls = is_attached && self.bcdr & DPPU_DPD != 0;
        Attachment {
            is_attached,
            listens: self.listens(),
            pulls_up: pulls && !is_host,
            pulls_down: pulls && is_host,
        }
    }

    /// Attach the USB, or detach it, after a change to what it `was`.
    fn attach(&mut self, was: Attachment, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = self.attachment();
        match now.listens {
            true if !was.listens => self.frames_start(cx.time()),
            true => {}
            false => self.frames.due = None,
        }
        if now.is_attached && !was.is_attached {
            if now.pulls_up && cx.time() < self.starts {
                return undefined("the USB attached within tSTARTUP of clearing PDWN of USB_CNTR");
            }
            self.clock_follow(cx).or_else(undefined)?;
            self.wires.phy.supply_check(cx)?;
            if cx.shared::<Shared>().inputs[&'A'].analog & PINS != 0 {
                return unmodelled("the USB attached with PA11 or PA12 in analog mode");
            }
        }
        if now == was {
            return Ok(());
        }
        cx.drive(self.wires.phy.pull_up, if now.pulls_up { Drive::PullUp } else { Drive::HighZ });
        for driver in self.wires.pull_downs {
            cx.drive(driver, if now.pulls_down { Drive::PullDown } else { Drive::HighZ });
        }
        let hold = match now.is_attached {
            true => Hold::Unstoppable("stopping the clock of the USB while it is attached"),
            false => Hold::Idle,
        };
        gate::hold_tell(self.gate, hold, cx);
        Ok(())
    }

    /// Check what the host needs to send.
    fn host_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.wires.phy.host_check(cx)?;
        self.bus_clock_check(cx)
    }

    /// Check what the device needs to answer the host.
    fn answer_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.wires.phy.answer_check(cx)?;
        self.bus_clock_check(cx)
    }

    fn bus_clock_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let clocks = &cx.shared::<Shared>().clocks;
        if clocks.hclk() / clocks.apb2_divider() < LEAST_PCLK2 {
            return undefined("the USB with PCLK2 below 12 MHz");
        }
        Ok(())
    }

    /// The endpoint that a token for `number` at `address` is for, with data
    /// that goes `way`, if the device has one enabled that takes it.
    fn endpoint_at(
        &self,
        (address, number): (u8, u8),
        way: Way,
        is_setup: bool,
    ) -> Result<Option<usize>, PeripheralFault> {
        let is_own = self.daddr == EF | u32::from(address);
        if !is_own || self.istr & RST_DCON != 0 {
            return Ok(None);
        }
        let is_for = |endpoint: &Endpoint| {
            endpoint.number() == u32::from(number) && endpoint.status(way) != DISABLED
        };
        let mut found = (0..8).filter(|&n| is_for(&self.endpoints[n]));
        let first = found.next();
        if found.next().is_some() {
            return undefined("two enabled endpoints of the USB with the same EA");
        }
        Ok(first.filter(|&n| !is_setup || self.endpoints[n].is_control()))
    }

    // ---- events ----

    /// Reset the USB, by the host or by USBRST.
    fn usb_reset(&mut self) {
        self.daddr = 0;
        self.endpoints.iter_mut().for_each(Endpoint::reset);
        self.frames = Frames { number: self.frames.number, ..Frames::default() };
        self.may_wake = false;
        self.channels_reset();
    }

    /// The host has let go of the reset at `now`.
    fn reset_end(&mut self, now: Time) {
        self.istr |= RST_DCON;
        self.frames_start(now);
    }

    /// Have the frame timer run from `now` on.
    fn frames_start(&mut self, now: Time) {
        self.frames.due = Some(now + FRAME);
        self.frames.heard = now;
    }

    /// There is a packet on the bus at `now`.
    fn heard(&mut self, now: Time) {
        self.frames.heard = now;
        (self.frames.is_resuming, self.may_wake) = (false, false);
    }

    fn start_of_frame(&mut self, number: u16, now: Time) {
        self.istr |= SOF;
        let frames = &mut self.frames;
        (frames.number, frames.lost) = (number, 0);
        frames.received = (frames.received + 1).min(2);
        frames.due = Some(now + FRAME + LATE);
    }

    /// A SOF has not come by `now`.
    fn frame_missed(&mut self, now: Time) {
        self.istr |= ESOF;
        let frames = &mut self.frames;
        frames.due = Some(now + FRAME);
        frames.lost = (frames.lost + 1).min(3);
        if frames.received < 2 {
            frames.received = 0;
        }
        if now - frames.heard >= FRAME * 3 && !frames.is_resuming {
            (frames.heard, frames.received) = (now, 0);
            self.istr |= SUSP;
        }
    }

    /// Something is on the bus at `now`, while the device is suspended.
    fn wake(&mut self, now: Time) {
        self.istr |= WKUP;
        self.cntr &= !SUSPEN;
        self.suspended_at = None;
        self.suspend_end(now);
    }

    fn suspend_end(&mut self, now: Time) {
        self.sleeps &= !self.clock.runs;
        self.frames_start(now);
        self.frames.is_resuming = true;
    }

    /// Lose the memory, if a Stop mode has had PWR switch it off.
    fn memory_follow(&mut self, cx: &BusCx) {
        let losses = cx.shared::<Shared>().u5.pram_losses;
        if std::mem::replace(&mut self.losses, losses) != losses {
            self.memory = Memory::new();
        }
    }

    // ---- the interrupt ----

    fn interrupts_now(&self) -> bool {
        self.status() & self.cntr & FLAGS != 0
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        self.request.note(before, self.interrupts_now(), cycle);
        result
    }

    // ---- registers ----

    /// USB_ISTR.
    fn status(&self) -> u32 {
        let connection = match self.host.speed {
            None => 0,
            Some(Speed::Full | Speed::High) => DCON_STAT,
            Some(Speed::Low) => DCON_STAT | LS_DCON,
        };
        let istr = self.istr | connection;
        // Section 71.6.2: isochronous and double-buffered endpoints first, and
        // of those of a kind the lowest.
        let has_ended = |endpoint: &Endpoint| [Way::Tx, Way::Rx].map(|way| endpoint.has_ended(way));
        let ended = (0..8).filter(|&n| has_ended(&self.endpoints[n]).contains(&true));
        let first = ended.min_by_key(|&n| {
            let endpoint = &self.endpoints[n];
            (!endpoint.is_isochronous() && !endpoint.is_double(), n)
        });
        let Some(n) = first else { return istr };
        let direction = if self.endpoints[n].has_ended(Way::Rx) { DIR } else { 0 };
        istr | CTR | direction | n as u32
    }

    /// USB_CNTR, as of `cycle`.
    fn control(&self, cycle: u64) -> u32 {
        let is_ready = self.suspended_at.is_some_and(|at| cycle >= at + SUSPENDS);
        self.cntr | if is_ready { SUSPRDY } else { 0 }
    }

    /// USB_FNR.
    fn frame(&self, cx: &BusCx) -> u32 {
        let line = |level, bit| if level == Level::High { bit } else { 0 };
        let [dp, dm] = self.wires.phy.connection.levels(cx.nets, cx.time());
        let lock = if self.frames.received == 2 { LCK } else { 0 };
        let lost = self.frames.lost << LSOF.trailing_zeros();
        line(dp, RXDP) | line(dm, RXDM) | lock | lost | u32::from(self.frames.number)
    }

    fn cntr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & L1RES != 0 {
            return unmodelled("link power management of the USB (USB_CNTR L1RES)");
        }
        if value & !(HOST | FLAGS | L2RES | SUSPEN | SUSPRDY | PDWN | USBRST) != 0 {
            return unmodelled(RESERVED);
        }
        if (value ^ self.cntr) & HOST != 0 && self.is_attached() {
            // "It must be set before enabling the USB peripheral."
            return undefined("HOST of USB_CNTR changed while the USB is attached");
        }
        let now = cx.time();
        let is_host = value & HOST != 0;
        let was = self.attachment();
        let old = std::mem::replace(&mut self.cntr, value & !SUSPRDY);
        let (sets, clears) = (value & !old, old & !value);
        if clears & PDWN != 0 {
            self.starts = now + START_UP;
        }
        if sets & USBRST != 0 {
            self.usb_reset();
        }
        if clears & USBRST != 0 && !is_host {
            // As the host's: see "exactly as it happens when receiving a RESET
            // signaling on the USB".
            // TODO: measure on hardware whether USBRST sets RST_DCON as it is
            // set or as it is cleared.
            self.istr |= RST_DCON;
        }
        if sets & SUSPEN != 0 {
            (self.sleeps, self.may_wake) = (true, !is_host);
            self.frames.due = None;
            self.suspend_settle(cx.cycle);
        }
        if clears & SUSPEN != 0 {
            self.suspended_at = None;
            if is_host {
                self.sleeps &= !self.clock.runs;
            } else {
                self.suspend_end(now);
            }
        }
        if is_host {
            self.resume_check(sets, clears)?;
        } else if sets & L2RES != 0 && !self.may_wake {
            return undefined("L2RES of USB_CNTR on a device that was not suspended by SUSPEN");
        }
        if sets & L2RES != 0 && !self.clock.runs {
            return undefined("L2RES of USB_CNTR without USB_ker_ck");
        }
        self.attach(was, cx)
    }

    fn bcdr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & DETECTION != 0 {
            return unmodelled("battery charging detection of the USB (USB_BCDR)");
        }
        // PS2DET, SDET, PDET and DCDET are read-only.
        if value & !(DPPU_DPD | 0xF0) != 0 {
            return unmodelled(RESERVED);
        }
        let was = self.attachment();
        self.bcdr = value & DPPU_DPD;
        self.attach(was, cx)
    }

    fn register_read(&mut self, offset: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CHEP0R..0x20 => self.endpoints[offset as usize / 4].value,
            reg::CNTR => self.control(cx.cycle),
            reg::ISTR => self.status(),
            reg::FNR => self.frame(cx),
            reg::DADDR => self.daddr,
            reg::LPMCSR => 0,
            reg::BCDR => self.bcdr,
            _ => return Err(self.names.no_model(offset)),
        })
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CHEP0R..0x20 | reg::DADDR if self.cntr & USBRST != 0 => {
                undefined("a write to an endpoint or the address of the USB with USBRST set")
            }
            reg::CHEP0R..0x20 if self.cntr & HOST != 0 => {
                self.channel_write(offset as usize / 4, value)
            }
            reg::CHEP0R..0x20 => self.endpoints[offset as usize / 4].write(value),
            reg::CNTR => self.cntr_write(value, cx),
            // "Writing 1 has no effect."
            reg::ISTR => {
                self.istr &= value;
                Ok(())
            }
            reg::DADDR | reg::LPMCSR if value > 0xFF => unmodelled(RESERVED),
            reg::DADDR => {
                self.daddr = value;
                Ok(())
            }
            reg::LPMCSR if value & 0b11 != 0 => {
                unmodelled("link power management of the USB (USB_LPMCSR)")
            }
            // FNR is read-only, and the rest of LPMCSR.
            reg::FNR | reg::LPMCSR => Ok(()),
            reg::BCDR => self.bcdr_write(value, cx),
            _ => Err(self.names.no_model(offset)),
        }
    }

    /// Check an access, and return its offset.
    fn access_check(&mut self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return unmodelled("the USB with its clock disabled in RCC_APB2ENR");
        }
        self.memory_follow(cx);
        // Without its clock it is at fault only once it is attached.
        let _ = self.clock_follow(cx);
        Ok(addr - self.base)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, cx)?;
        if offset >= reg::SRAM {
            memory::size_check(size == Size::Word)?;
            let (value, is_early) = self.memory.read((offset - reg::SRAM) as usize, cx.time());
            if is_early {
                let by =
                    "a read of the USB SRAM within 800 ns of CTR (ES0587 rev 6 section 2.20.1)";
                cx.report(Finding::erratum(cx.time(), by));
            }
            return Ok(value);
        }
        if size != Size::Word {
            return unmodelled("an access to a register of the USB that is not of a word");
        }
        self.register_read(offset, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.access_check(addr, cx)?;
        if offset >= reg::SRAM {
            memory::size_check(size == Size::Word)?;
            self.memory.write((offset - reg::SRAM) as usize, value);
            return Ok(());
        }
        if size != Size::Word {
            return unmodelled("an access to a register of the USB that is not of a word");
        }
        self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx))
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = self.request.at(cycle, self.interrupts_now(), self.clock.runs);
        if requests { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        // Standby and Shutdown reset it.
        let stops = mode.is_some() && shared.standby.is_none();
        if stops && self.is_attached() {
            if shared.lpms > 1 {
                return unmodelled(
                    "Stop 2 or Stop 3 mode, in which the USB has no function, while it is attached",
                );
            }
            if self.control(cx.cycle) & SUSPRDY == 0 {
                return undefined("Stop mode with the USB attached and SUSPRDY of USB_CNTR clear");
            }
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clock.stop(cx);
        // The reset is not the memory's.
        let (memory, losses) = (self.memory.clone(), self.losses);
        *self = Regs { memory, losses, ..initial.clone() };
        Ok(())
    }
}
