//! The USB controller's side of the bus, on the 48 MHz clock from the PLL.
//!
//! The registers are on the CPU's bus, and the bus's events are heard with a
//! clock of their own, Atmel-7766J section 21.2. So the controller is two
//! peripherals: the registers in [`usb`](super), and this one, in an
//! oscillator that runs while the PLL gives it a clock and USBCON lets it in.
//! What one tells the other goes through the [`Link`] that they share, and a
//! net says that there is something new.
//!
//! The registers take up what this side hears at the CPU's next edge. The
//! datasheets do not say how long the controller takes to set a flag.

use std::future::Future;
use std::pin::Pin;

use microsim_core::PeripheralFault;
use microsim_core::chip::{DomainId, OscillatorSource};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Clock, Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::Packet;
use microsim_proto::usb::{Connection, Event, LineState, Pins, Role, Transceiver};

use crate::Shared;
use crate::pll::UsbClock;

/// The frequency of the controller's clock. Section 21.2: "The USB controller
/// requires a 48MHz ±0.25% reference clock (for Full-Speed operation)".
pub(crate) const CLOCK_HZ: u64 = 48_000_000;

/// How long SE0 has lasted as the transceiver takes it for a reset.
const DETECTED: Time = Time::from_ns(2500);

const UNCLOCKED: PeripheralFault = PeripheralFault::Undefined {
    what: "a USB host signalling while the USB controller has no 48 MHz clock from the PLL \
           (PLLCSR PLLE, PLOCK)",
};

const TRANSFER: PeripheralFault =
    PeripheralFault::Unmodelled { what: "a USB transaction with the device" };

const CORRUPTED: PeripheralFault =
    PeripheralFault::Unmodelled { what: "a USB packet with an error (UDMFN FNCERR)" };

/// What this side heard on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Heard {
    /// SE0 for as long as the controller takes for a reset, which goes on.
    Reset,
    EndOfReset,
    /// A start-of-frame packet with this frame number.
    StartOfFrame(u16),
    /// The bus has been idle for 3 ms.
    Suspend,
    /// The host's resume signalling, to its end.
    EndOfResume,
}

/// What the registers, the PLL and this side share.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Link {
    /// The controller's clock domain.
    domain: Option<DomainId>,
    /// The clock that the PLL gives.
    clock: UsbClock,
    /// Whether USBCON lets the clock in: USBE set and FRZCLK clear.
    open: bool,
    /// The address that the device answers to.
    address: u8,
    /// What was heard and the registers have yet to take up.
    pub(super) heard: Vec<Heard>,
}

impl Link {
    /// The link of a controller in `domain`.
    pub(crate) fn new(domain: DomainId) -> Self {
        Link { domain: Some(domain), ..Link::default() }
    }

    /// Whether the chip has a USB controller.
    pub(crate) fn is_present(&self) -> bool {
        self.domain.is_some()
    }

    /// The clock that the controller runs from: its frequency, and when its
    /// edge 0 comes.
    fn running(&self) -> Option<(u64, Time)> {
        match self.clock {
            UsbClock::Runs { hz, from } if self.open => Some((hz, from)),
            _ => None,
        }
    }

    /// Whether the controller has a clock at `now`.
    pub(super) fn clocked(&self, now: Time) -> bool {
        self.running().is_some_and(|(_, from)| from <= now)
    }

    /// What signalling on the bus at `now` faults with while USBCON lets a
    /// clock in that is not there or not right.
    pub(super) fn missing_clock(&self, now: Time) -> Option<PeripheralFault> {
        match &self.clock {
            _ if !self.open || self.clocked(now) => None,
            UsbClock::Unusable(what) => Some(PeripheralFault::Undefined { what }),
            _ => Some(UNCLOCKED),
        }
    }
}

/// Change the link, if `change` changes it, and have the controller's
/// oscillator run as the link then says.
fn update(cx: &mut BusCx, change: impl FnOnce(&mut Link)) {
    let before = &cx.shared::<Shared>().usb;
    let mut link = before.clone();
    change(&mut link);
    if link == *before {
        return;
    }
    let was = before.running();
    if let Some(domain) = link.domain
        && link.running() != was
    {
        match link.running() {
            Some((hz, from)) => {
                // In step with the PLL, from its next edge on.
                let clock = Clock::starting(hz, from);
                let next = clock.edge_at_or_after(cx.time() + Time::from_ps(1));
                let first = clock.time_of_edge(next);
                cx.switch_oscillator(domain, OscillatorSource::Own { hz, first });
            }
            None => cx.stop_oscillator(domain),
        }
    }
    cx.shared_mut::<Shared>().usb = link;
}

/// The PLL gives the controller `clock` now.
pub(crate) fn clock_from_pll(cx: &mut BusCx, clock: UsbClock) {
    update(cx, |link| link.clock = clock);
}

/// USBCON lets the clock in if `open`, and the device answers to `address`.
pub(super) fn set(cx: &mut BusCx, open: bool, address: u8) {
    update(cx, |link| (link.open, link.address) = (open, address));
}

/// Take what was heard since the last time.
pub(super) fn take_heard(cx: &mut BusCx) -> Vec<Heard> {
    // Lending it to be changed has the chip poll others.
    if cx.shared::<Shared>().usb.heard.is_empty() {
        return Vec::new();
    }
    std::mem::take(&mut cx.shared_mut::<Shared>().usb.heard)
}

/// What this side is wired to.
#[derive(Clone, Copy)]
pub(crate) struct Wires {
    pub pins: Pins,
    pub connection: Connection,
    /// High while the device is attached.
    pub attached: NetId,
    /// Changes with each thing heard.
    pub heard: DriverId,
    /// How long SE0 lasts before the controller takes it for a reset.
    pub reset_after: Time,
}

#[derive(Clone)]
pub(crate) struct Bus {
    wires: Wires,
    /// What `wires.heard` drives.
    level: Drive,
}

/// It has no registers, so the chip never maps an address to it.
impl MemoryMapped for Bus {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the USB controller's side of the bus has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the USB controller's side of the bus has no registers")
    }
}

impl Registers for Bus {}

/// The controller's side of the bus.
pub(crate) fn placed(wires: Wires) -> Async<Bus> {
    Async::new(Bus { wires, level: Drive::Low }, behaviour)
}

/// Listen to the bus while the device is attached.
async fn behaviour(cx: Cx<Bus>) {
    let wires = cx.regs(|bus| bus.wires);
    loop {
        let changed = cx.changed(wires.attached);
        if Cx::level(&cx, wires.attached) != Level::High {
            changed.await;
            continue;
        }
        let detached: Pin<Box<dyn Future<Output = ()> + Send>> = Box::pin(changed);
        first([detached, Box::pin(listen(cx, wires))]).await;
    }
}

/// Tell the registers what happens on the bus.
async fn listen(cx: Cx<Bus>, wires: Wires) {
    let mut bus = Transceiver::connect(cx, wires.connection, Role::Device);
    loop {
        match bus.next_event().await {
            Event::Reset => reset(cx, &bus, wires).await,
            Event::Suspend => hear(cx, Heard::Suspend),
            Event::Resume => resume(cx, &bus, wires.pins).await,
            Event::Packet(Ok(Packet::Sof { frame })) => hear(cx, Heard::StartOfFrame(frame)),
            Event::Packet(Ok(Packet::Token { address, .. })) => {
                let own = cx.access(|_, bus| bus.shared::<Shared>().usb.address);
                if own == address && clocked(cx) {
                    cx.fault(TRANSFER);
                }
            }
            // It can be a start-of-frame packet, which FNCERR and SOFI tell of,
            // or another, which is ignored.
            Event::Packet(Err(_)) if clocked(cx) => cx.fault(CORRUPTED),
            // Of a transaction with another device, or not heard.
            Event::Packet(_) => {}
        }
    }
}

/// See a reset through that the transceiver has heard. SE0 that ends before it
/// has lasted for `wires.reset_after` is none.
async fn reset(cx: Cx<Bus>, bus: &Transceiver<Cx<Bus>>, wires: Wires) {
    let more = wires.reset_after - DETECTED;
    if cx.within(more, leaves(cx, bus, wires.pins, LineState::Se0)).await.is_some() {
        return;
    }
    hear(cx, Heard::Reset);
    leaves(cx, bus, wires.pins, LineState::Se0).await;
    hear(cx, Heard::EndOfReset);
}

/// See resume signalling through: K, and then a short SE0. A longer one is a
/// reset, which the transceiver hears next.
///
/// The transceiver also says so of signalling that it has reported as neither.
async fn resume(cx: Cx<Bus>, bus: &Transceiver<Cx<Bus>>, pins: Pins) {
    if bus.line_state() != LineState::K {
        return;
    }
    leaves(cx, bus, pins, LineState::K).await;
    let ends = cx.within(DETECTED, leaves(cx, bus, pins, LineState::Se0)).await.is_some();
    if ends && bus.line_state() == LineState::J {
        hear(cx, Heard::EndOfResume);
    }
}

/// Wait for the bus to be in another state than `state`.
async fn leaves(cx: Cx<Bus>, bus: &Transceiver<Cx<Bus>>, pins: Pins, state: LineState) {
    while bus.line_state() == state {
        first([cx.changed(pins.dp), cx.changed(pins.dm)]).await;
    }
}

/// Whether the controller has its clock. The function hears the bus also while
/// its clock is stopped, as the bus is not on it.
fn clocked(cx: Cx<Bus>) -> bool {
    cx.access(|_, bus| bus.shared::<Shared>().usb.clocked(bus.time()))
}

/// Tell the registers of something heard. Atmel-7799E section 20.4.3: these
/// events "are synchronous and will be detected only if the USB clock is
/// enabled".
fn hear(cx: Cx<Bus>, heard: Heard) {
    if !clocked(cx) {
        return;
    }
    cx.access(|side, bus| {
        bus.shared_mut::<Shared>().usb.heard.push(heard);
        side.level = if side.level == Drive::Low { Drive::High } else { Drive::Low };
        bus.pass_on(side.wires.heard, side.level);
    });
}
