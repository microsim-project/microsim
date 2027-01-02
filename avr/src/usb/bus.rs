//! The USB controller's side of the bus, on the 48 MHz clock from the PLL.
//!
//! The registers are on the CPU's bus, and the bus's events are heard with a
//! clock of their own, Atmel-7766J section 21.2. So the controller is two
//! peripherals: the registers in [`usb`](super), and this one, in an
//! oscillator that runs while the PLL gives it a clock and USBCON lets it in.
//! What one tells the other goes through the [`Link`] that they share, as do
//! the [`Endpoints`], and a net says that there is something new.
//!
//! The registers take up what this side hears at the CPU's next edge. The
//! datasheets do not say how long the controller takes to set a flag.

use std::future::Future;
use std::pin::Pin;

use microsim_core::chip::{DomainId, OscillatorSource};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Clock, Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, PacketError, TokenPid};
use microsim_proto::usb::{Connection, Event, LineState, Pins, Role, Speed, Transceiver};

use super::endpoints::Endpoints;
use super::endpoints::transactions::{InAnswer, OutAnswer};
use crate::Shared;
use crate::pll::UsbClock;

/// The frequency of the controller's clock. Section 21.2: "The USB controller
/// requires a 48MHz ±0.25% reference clock (for Full-Speed operation)".
pub(crate) const CLOCK_HZ: u64 = 48_000_000;

/// The PIDs of data with their check fields (USB 2.0 section 8.3.1, table 8-1).
const DATA0: u8 = 0xC3;
const DATA1: u8 = 0x4B;

/// How long SE0 has lasted as the transceiver takes it for a reset.
const DETECTED: Time = Time::from_ns(2500);

/// How long after RMWKUP is set the controller signals a remote wake-up.
///
/// Section 22.10: "This will automatically be done by the controller after 5ms
/// of inactivity on the USB line." An ATmega32U4 on a Pro Micro board starts
/// 2.0 ms after the write also on a bus that has been idle for 50 ms and more.
/// The two agree, as the bus is suspended after 3 ms.
const WAKE_UP_AFTER: Time = Time::from_ms(2);

/// How long the controller signals a remote wake-up for.
///
/// The datasheets do not say, and USB 2.0 section 7.1.7.7 has a device do so
/// for 1 ms to 15 ms. An ATmega32U4 on a Pro Micro board clears RMWKUP 4.36 ms
/// after it sets UPRSMI.
const WAKE_UP: Time = Time::from_us(4360);

pub(super) const PREEMPTED: PeripheralFault = PeripheralFault::Undefined {
    what: "a USB host ending the suspend before the remote wake-up that UDCON RMWKUP asks for",
};

const UNCLOCKED: PeripheralFault = PeripheralFault::Undefined {
    what: "a USB host signalling while the USB controller has no 48 MHz clock from the PLL \
           (PLLCSR PLLE, PLOCK)",
};

/// Section 21.4: "For USB full-speed operation only external crystal oscillator
/// or external source clock can be used."
const INACCURATE: PeripheralFault = PeripheralFault::Undefined {
    what: "USB at full speed with the PLL on the RC oscillator (PLLFRQ PINMUX, CLKSEL0)",
};

const BROKEN: PeripheralFault = PeripheralFault::Undefined {
    what: "data for a USB isochronous endpoint with an error other than of its CRC",
};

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
    /// The controller starts to signal a remote wake-up.
    WakeUp,
    /// The controller has let go of the bus after a remote wake-up.
    EndOfWakeUp,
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
    /// The speed that the device attaches at.
    speed: Speed,
    /// The address that the device answers to.
    address: u8,
    /// The device is sending a packet or a remote wake-up.
    pub(super) sending: bool,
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

    /// The clock from the PLL, if it is good enough: its frequency, and when
    /// its edge 0 comes.
    fn source(&self) -> Option<(u64, Time)> {
        match self.clock {
            UsbClock::Runs { is_rc: true, .. } if self.speed == Speed::Full => None,
            UsbClock::Runs { hz, from, .. } => Some((hz, from)),
            _ => None,
        }
    }

    /// The clock that the controller runs from, as [`Self::source`] gives it.
    fn running(&self) -> Option<(u64, Time)> {
        self.source().filter(|_| self.open)
    }

    /// Whether the PLL gives a clock at `now`, whether or not USBCON lets it
    /// in.
    pub(super) fn has_source(&self, now: Time) -> bool {
        self.source().is_some_and(|(_, from)| from <= now)
    }

    /// Whether the controller has a clock at `now`.
    pub(super) fn clocked(&self, now: Time) -> bool {
        self.running().is_some_and(|(_, from)| from <= now)
    }

    /// What signalling on the bus faults with while USBCON lets a clock in that
    /// is not there or not right.
    ///
    /// A PLL that has yet to lock is no fault: the controller misses the bus
    /// until then. The datasheets do not say so, but the firmware of the
    /// Arduino Uno's ATmega16U2 works on hardware. After each reset of the bus
    /// it starts the PLL anew as the host's first start-of-frame packet sets
    /// WAKEUPI, with FRZCLK clear.
    pub(super) fn missing_clock(&self) -> Option<PeripheralFault> {
        match &self.clock {
            _ if !self.open => None,
            UsbClock::Runs { is_rc: true, .. } if self.speed == Speed::Full => Some(INACCURATE),
            UsbClock::Runs { .. } => None,
            UsbClock::Unusable(what) => Some(PeripheralFault::Undefined { what }),
            UsbClock::Stopped => Some(UNCLOCKED),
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
                cx.oscillator_switch(domain, OscillatorSource::Own { hz, first });
            }
            None => cx.oscillator_stop(domain),
        }
    }
    cx.shared_mut::<Shared>().usb = link;
}

/// The PLL gives the controller `clock` now.
pub(crate) fn clock_from_pll(cx: &mut BusCx, clock: UsbClock) {
    update(cx, |link| link.clock = clock);
}

/// USBCON lets the clock in if `open`, and the device is one of `speed` that
/// answers to `address`.
pub(super) fn set(cx: &mut BusCx, open: bool, speed: Speed, address: u8) {
    update(cx, |link| (link.open, link.speed, link.address) = (open, speed, address));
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
    /// High from when the firmware asks for a remote wake-up to its end, while
    /// the controller has its clock.
    pub wake_up: NetId,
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
        // It can have been in the middle of a packet.
        if cx.access(|_, bus| bus.shared::<Shared>().usb.sending) {
            wires.connection.release(&cx);
            sending(cx, false);
        }
    }
}

/// Tell the registers what happens on the bus.
async fn listen(cx: Cx<Bus>, wires: Wires) {
    let speed = cx.access(|_, bus| bus.shared::<Shared>().usb.speed);
    let mut bus = Transceiver::connect(cx, wires.connection.with_speed(speed), Role::Device);
    let mut suspended = false;
    loop {
        let event = if suspended {
            let Some(event) = suspended_event(cx, &mut bus, wires).await else {
                wake_up(cx, &mut bus, wires.pins).await;
                suspended = false;
                continue;
            };
            event
        } else {
            bus.next_event().await
        };
        suspended = event == Event::Suspend;
        match event {
            Event::Reset => reset(cx, &bus, wires).await,
            Event::Suspend => hear(cx, Heard::Suspend),
            Event::Resume => resume(cx, &bus, wires.pins).await,
            Event::Packet(Ok(Packet::Sof { frame })) => hear(cx, Heard::StartOfFrame(frame)),
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => {
                let own = cx.access(|_, bus| bus.shared::<Shared>().usb.address);
                if own == address && clocked(cx) {
                    transact(cx, &mut bus, pid, endpoint.into()).await;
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

/// Wait on the suspended bus for what it does next, or return `None` when it is
/// time to signal the remote wake-up that the firmware has asked for.
///
/// The datasheets do not say what becomes of a request where the host resumes
/// or resets the bus first: it faults.
async fn suspended_event(
    cx: Cx<Bus>,
    bus: &mut Transceiver<Cx<Bus>>,
    wires: Wires,
) -> Option<Event> {
    type Waiting<'a> = Pin<Box<dyn Future<Output = Option<Event>> + Send + 'a>>;
    let event: Waiting = Box::pin(async { Some(bus.next_event().await) });
    let wake_up: Waiting = Box::pin(async {
        loop {
            while Cx::level(&cx, wires.wake_up) != Level::High {
                cx.changed(wires.wake_up).await;
            }
            cx.within(WAKE_UP_AFTER, cx.changed(wires.wake_up)).await?;
        }
    });
    let (_, event) = first([event, wake_up]).await;
    if event.is_some() && Cx::level(&cx, wires.wake_up) == Level::High {
        cx.fault(PREEMPTED);
    }
    event
}

/// Signal a remote wake-up, and see the host's resume signalling through, which
/// takes over from it.
async fn wake_up(cx: Cx<Bus>, bus: &mut Transceiver<Cx<Bus>>, pins: Pins) {
    hear(cx, Heard::WakeUp);
    sending(cx, true);
    bus.resume_send(WAKE_UP).await;
    sending(cx, false);
    hear(cx, Heard::EndOfWakeUp);
    resume(cx, bus, pins).await;
}

/// Take part in the transaction that a token to endpoint `n` starts. One that
/// the endpoint does not take part in, such as an IN from an OUT endpoint, gets
/// no answer.
async fn transact(cx: Cx<Bus>, bus: &mut Transceiver<Cx<Bus>>, pid: TokenPid, n: usize) {
    if !endpoints(cx, |endpoints| endpoints.answers(n)) {
        return;
    }
    let (control, is_in) = endpoints(cx, |all| (all.is_control(n), all.is_in(n)));
    let isochronous = endpoints(cx, |all| all.is_isochronous(n));
    match pid {
        TokenPid::Out if isochronous && !is_in => isochronous_out(cx, bus, n).await,
        TokenPid::In if isochronous && is_in => isochronous_in(cx, bus, n).await,
        TokenPid::Setup if control => setup(cx, bus, n).await,
        TokenPid::Out if !is_in => out(cx, bus, n).await,
        TokenPid::In if control || is_in => r#in(cx, bus, n).await,
        // Full speed has no PING.
        TokenPid::Setup | TokenPid::Out | TokenPid::In | TokenPid::Ping => {}
    }
}

/// Take the request of a SETUP. One that is not 8 bytes of DATA0 is none (USB
/// 2.0 sections 8.5.3 and 9.3), and the datasheets do not say what the
/// controller does with it: it is a finding, and gets no answer.
async fn setup(cx: Cx<Bus>, bus: &mut Transceiver<Cx<Bus>>, n: usize) {
    let Some(Ok(Packet::Data { pid, data })) = bus.response_receive().await else { return };
    let Some(request) = data.try_into().ok().filter(|_| pid == DataPid::Data0) else {
        return report(cx, "USB, a SETUP whose data is not eight bytes of DATA0");
    };
    send(cx, bus, &Packet::Handshake(HandshakePid::Ack)).await;
    if let Err(fault) = endpoints(cx, |endpoints| endpoints.setup_take(n, request)) {
        return cx.fault(fault);
    }
    tell(cx);
}

/// Answer the data of an OUT. Data with an error gets no answer (USB 2.0
/// section 8.4.6.3).
async fn out(cx: Cx<Bus>, bus: &mut Transceiver<Cx<Bus>>, n: usize) {
    let Some(Ok(Packet::Data { pid, data })) = bus.response_receive().await else { return };
    let answer = endpoints(cx, |endpoints| endpoints.answer_out(n, pid));
    let handshake = match answer {
        OutAnswer::Take | OutAnswer::Repeated => HandshakePid::Ack,
        OutAnswer::Nak => HandshakePid::Nak,
        OutAnswer::Stall => HandshakePid::Stall,
    };
    send(cx, bus, &Packet::Handshake(handshake)).await;
    if let Err(fault) = endpoints(cx, |endpoints| endpoints.answered_out(n, answer, data)) {
        return cx.fault(fault);
    }
    tell(cx);
}

/// Answer an IN, and wait for the host to acknowledge data. Without that the
/// data goes again with the next IN (USB 2.0 section 8.6.4).
async fn r#in(cx: Cx<Bus>, bus: &mut Transceiver<Cx<Bus>>, n: usize) {
    let refusal = match endpoints(cx, |endpoints| endpoints.answer_in(n)) {
        InAnswer::Data(pid, data) => {
            send(cx, bus, &Packet::Data { pid, data }).await;
            match bus.response_receive().await {
                Some(Ok(Packet::Handshake(HandshakePid::Ack))) => {
                    endpoints(cx, |endpoints| endpoints.acknowledged(n));
                    tell(cx);
                }
                Some(Ok(_)) => report(cx, "USB, a response from the host other than ACK"),
                _ => {}
            }
            return;
        }
        InAnswer::Nak => HandshakePid::Nak,
        InAnswer::Stall => HandshakePid::Stall,
    };
    send(cx, bus, &Packet::Handshake(refusal)).await;
    endpoints(cx, |endpoints| endpoints.refused_in(n, refusal == HandshakePid::Stall));
    tell(cx);
}

/// Take the data of an OUT to an isochronous endpoint, whether DATA0 or DATA1,
/// without a handshake (USB 2.0 section 8.5.5).
///
/// Section 22.15.2: "A CRC error can occur during OUT stage if the USB
/// controller detects a bad received packet." The datasheets do not say what
/// another kind of error does: it faults.
async fn isochronous_out(cx: Cx<Bus>, bus: &mut Transceiver<Cx<Bus>>, n: usize) {
    let bytes = match bus.response_bytes_receive().await {
        None => return,
        Some(Ok(bytes)) => bytes,
        Some(Err(_)) => return cx.fault(BROKEN),
    };
    let (pid, data, corrupted) = match Packet::from_bytes(&bytes) {
        Ok(Packet::Data { pid, data }) => (pid, data, false),
        Ok(_) => return,
        Err(error) => {
            report(cx, error.describe());
            let pid = match bytes.first() {
                Some(&DATA0) => DataPid::Data0,
                Some(&DATA1) => DataPid::Data1,
                _ => return cx.fault(BROKEN),
            };
            if error != PacketError::Crc {
                return cx.fault(BROKEN);
            }
            // Without the PID and the CRC.
            (pid, bytes[1..bytes.len() - 2].to_vec(), true)
        }
    };
    if let Err(fault) = endpoints(cx, |all| all.isochronous_out(n, pid, data, corrupted)) {
        return cx.fault(fault);
    }
    tell(cx);
}

/// Answer an IN from an isochronous endpoint with DATA0, which the host does
/// not acknowledge (USB 2.0 section 8.5.5).
///
/// The datasheets do not say what the controller sends where it has no packet.
/// USB 2.0 section 5.6.4 has an endpoint that is asked too often return a
/// zero-length one, and the model sends that.
// TODO: check on hardware.
async fn isochronous_in(cx: Cx<Bus>, bus: &mut Transceiver<Cx<Bus>>, n: usize) {
    let data = endpoints(cx, |endpoints| endpoints.isochronous_in(n));
    let has_data = data.is_some();
    let packet = Packet::Data { pid: DataPid::Data0, data: data.unwrap_or_default() };
    send(cx, bus, &packet).await;
    endpoints(cx, |endpoints| match has_data {
        true => endpoints.acknowledged(n),
        false => endpoints.underflow(n),
    });
    tell(cx);
}

async fn send(cx: Cx<Bus>, bus: &mut Transceiver<Cx<Bus>>, packet: &Packet) {
    sending(cx, true);
    bus.send_next(packet).await;
    sending(cx, false);
}

fn sending(cx: Cx<Bus>, sending: bool) {
    cx.access(|_, bus| bus.shared_mut::<Shared>().usb.sending = sending);
}

fn endpoints<T>(cx: Cx<Bus>, access: impl FnOnce(&mut Endpoints) -> T) -> T {
    cx.access(|_, bus| access(&mut bus.shared_mut::<Shared>().usb_endpoints))
}

fn report(cx: Cx<Bus>, by: &'static str) {
    let dp = cx.regs(|bus| bus.wires.pins.dp);
    Context::report(&cx, Finding::protocol(dp, Context::now(&cx), by));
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
    cx.access(|_, bus| bus.shared_mut::<Shared>().usb.heard.push(heard));
    tell(cx);
}

/// Tell the registers that there is something new.
fn tell(cx: Cx<Bus>) {
    cx.access(|side, bus| {
        side.level = if side.level == Drive::Low { Drive::High } else { Drive::Low };
        bus.pass_on(side.wires.heard, side.level);
    });
}
