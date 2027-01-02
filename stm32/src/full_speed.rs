//! What the USB peripherals of the STM32U5 series have in common:
//! the transceiver on D+ and D-, which are PA12 and PA11, its clock and its
//! supply, and the packets that it sends and receives. They are the USB, the
//! OTG_FS and the OTG_HS, whose transceiver is a PHY with a PLL of its own.
//!
//! DS14216 rev 5 table 138, DS13737 rev 10 table 150 and DS13086 rev 10 table
//! 152 have the same values.

use std::pin::Pin;

use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, PacketError, Pid};
use microsim_proto::usb::{Connection, Event, HIGH_SPEED_BIT_RATE, Pins, Transceiver};

use crate::pwr::u5::USV_SET;
use crate::pwr::u5::usb::phy_check;
use crate::syscfg::u5::{PHY_ENABLED, phy_clock_hz};
use crate::{Context, PeripheralDescription, Shared, mco};

#[cfg(test)]
pub mod device;
pub mod host;

/// The pads of D+ and D-, DS14216 rev 5 table 27.
const PADS: [&str; 2] = ["PA12", "PA11"];

/// Section 71.4.3: "USB_ker_ck (48 MHz) for the main protocol logic".
pub const CLOCK_HZ: u64 = 48_000_000;

/// The clock of the OTG_HS, from the PLL of its PHY: the bits of high speed,
/// of which those of full speed are a multiple.
const HIGH_SPEED_CLOCK_HZ: u64 = HIGH_SPEED_BIT_RATE;

/// The edges of the 48 MHz clock in a millisecond.
const EDGES: u64 = CLOCK_HZ / 1000;

/// How far from that they may be for the device to answer: USB 2.0 section
/// 7.1.11.
const ANSWERS: Time = Time::from_ns(2500);

/// How far they may be for a host to send: "0.05%" (the same).
const HOSTS: Time = Time::from_ns(500);

/// How far they may be for it to hear the host, so that the CRS can go by the
/// SOF. A receiver finds its place again at each edge, which bit stuffing has
/// at least every seventh bit, so this is half a bit in seven.
const HEARS: Time = Time::from_ps(1_000_000_000 / 14);

/// A frame of full speed.
pub const FRAME: Time = Time::from_ms(1);

/// The pull-up on D+ while the bus is idle, RPUI: DS14216 rev 5 table 138, the
/// middle of 900 to 1575 ohms.
pub const PULL_UP: Electrical = Electrical { pull_up: 1237.5, ..Electrical::PLACEHOLDER };
/// For the nets inside the chip, which nothing outside loads.
pub const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// DS14216 rev 5 table 138 and DS13086 rev 10 table 152: "USB functionality is
/// ensured down to 2.7 V".
const LEAST_VDDUSB: Voltage = Voltage::from_mv(2700);

/// The same for the PHY of the OTG_HS: DS13633 rev 3 table 151, "ensured down
/// to 3 V".
const LEAST_VDDUSB_HS: Voltage = Voltage::from_mv(3000);

/// How far the reference clock of that PHY may be from what it expects, in a
/// millisecond: RM0456 rev 7 section 11.4.19, "with an accuracy of ± 400 ppm".
const REFERENCE: Time = Time::from_ns(400);

pub type Bus<R> = Transceiver<Cx<R>>;
pub type Task = Pin<Box<dyn Future<Output = ()> + Send>>;

/// The transceiver, and what it is wired to.
#[derive(Clone, Copy)]
pub struct Phy {
    pub pins: Pins,
    pub connection: Connection,
    pub pull_up: DriverId,
    /// The net of the kernel clock, or of the PHY's reference clock.
    pub clock: NetId,
    kind: Kind,
    /// The net of PWR's USV.
    usv: NetId,
    /// VDDUSB against its ground, if the board has rails.
    supply: Option<(NetId, NetId)>,
    /// The driver of NOE, which the OTG_HS has not.
    noe: Option<DriverId>,
}

/// Which transceiver it is.
#[derive(Clone, Copy)]
enum Kind {
    FullSpeed,
    /// The PHY of the OTG_HS, with the net of EN in SYSCFG_OTGHSPHYCR.
    HighSpeed(NetId),
}

impl Phy {
    /// The transceiver of a peripheral whose signal `noe` is low while it
    /// drives the bus.
    pub fn add(noe: &str, cx: &mut Context) -> Phy {
        let noe = output_add(noe, Drive::High, cx).1;
        Phy::with(Kind::FullSpeed, mco::USB, Some(noe), cx)
    }

    /// The PHY of the OTG_HS.
    pub fn add_hs(cx: &mut Context) -> Phy {
        let enable = cx.signal(PHY_ENABLED);
        Phy::with(Kind::HighSpeed(enable), mco::OTG_HS_PHY, None, cx)
    }

    fn with(kind: Kind, clock: &str, noe: Option<DriverId>, cx: &mut Context) -> Phy {
        let [dp, dm] = PADS.map(|pad| cx.pin(pad));
        let pins = Pins { dp, dm };
        let connection = Connection::new(cx.sim, pins, "the USB device");
        let pull_up = cx.sim.driver_add(dp, PULL_UP);
        let connection = match kind {
            Kind::FullSpeed => connection,
            Kind::HighSpeed(_) => connection.with_high_speed(cx.sim, Some(pull_up)),
        };
        Phy {
            pins,
            connection,
            pull_up,
            clock: cx.signal(clock),
            kind,
            usv: cx.signal(USV_SET),
            supply: cx.sim.rails(cx.sim.component()).map(|rails| (rails.vcc, rails.gnd)),
            noe,
        }
    }

    /// The clock that the protocol runs on, in hertz.
    fn protocol_hz(&self) -> u64 {
        match self.kind {
            Kind::FullSpeed => CLOCK_HZ,
            Kind::HighSpeed(_) => HIGH_SPEED_CLOCK_HZ,
        }
    }

    /// The net that is high while SYSCFG has the PHY of the OTG_HS enabled.
    pub fn enable(&self) -> Option<NetId> {
        match self.kind {
            Kind::FullSpeed => None,
            Kind::HighSpeed(enable) => Some(enable),
        }
    }

    /// Drive NOE, if there is one.
    pub fn noe_drive<R>(&self, cx: Cx<R>, drive: Drive) {
        if let Some(noe) = self.noe {
            cx.drive(noe, drive);
        }
    }

    /// The next edge of the clock, if its edges in a millisecond are within
    /// `tolerance` of 48 MHz, or for the PHY of the OTG_HS within its own of
    /// what CLKSEL says.
    // TODO: measure on hardware how long that PHY takes until its PLL runs. No
    // document has it. The model has it run at once.
    fn clock_edge(&self, cx: &BusCx, tolerance: Time) -> Result<Time, &'static str> {
        let now = cx.time();
        let (count, tolerance, none, off) = match self.kind {
            Kind::FullSpeed => (
                EDGES,
                tolerance,
                "the USB attached without USB_ker_ck, which RCC_CCIPR1's ICLKSEL selects",
                "the USB attached with USB_ker_ck not at 48 MHz",
            ),
            Kind::HighSpeed(enable) => {
                let setup = cx.shared::<Shared>().u5.otg_hs_phy;
                let expected = phy_clock_hz(setup).filter(|_| cx.nets.level(enable) == Level::High);
                let Some(hz) = expected else {
                    return Err(
                        "the OTG_HS on a bus with its PHY off (EN in SYSCFG_OTGHSPHYCR clear)",
                    );
                };
                (
                    hz / 1000,
                    tolerance.min(REFERENCE),
                    "the OTG_HS on a bus without the clock of its PHY, which OTGHSPHYEN of \
                     RCC_AHB2ENR1 switches on and OTGHSSEL of RCC_CCIPR2 selects, where PLL1 has \
                     to run from the HSE",
                    "the OTG_HS on a bus with the clock of its PHY not within 400 ppm of what \
                     CLKSEL in SYSCFG_OTGHSPHYCR says",
                )
            }
        };
        let (_, wave) = cx.nets.wave_at(self.clock, now);
        let edges = wave.edges_to(Level::High);
        let edge = |n| edges.and_then(|edges| edges.nth_after(now, n));
        let (Some(first), Some(last)) = (edge(1), edge(1 + count)) else { return Err(none) };
        if last - first > FRAME + tolerance || last - first + tolerance < FRAME {
            return Err(off);
        }
        Ok(first)
    }

    /// Refuse a VDDUSB that is isolated or too low, and for the OTG_HS a lack
    /// of its own supply.
    pub fn supply_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let (least, low) = match self.kind {
            Kind::FullSpeed => (LEAST_VDDUSB, "the USB attached with VDDUSB below 2.7 V"),
            Kind::HighSpeed(_) => {
                phy_check(cx).map_err(|what| PeripheralFault::Undefined { what })?;
                (LEAST_VDDUSB_HS, "the OTG_HS on a bus with VDDUSB below 3.0 V")
            }
        };
        if cx.nets.level(self.usv) != Level::High {
            let what = "the USB attached with VDDUSB isolated (USV in PWR_SVMCR clear)";
            return Err(PeripheralFault::Undefined { what });
        }
        let level = self.supply.map(|(vddusb, gnd)| cx.nets.crossing(vddusb, gnd, least));
        match level {
            Some(Level::High) => Ok(()),
            Some(Level::Low) => Err(PeripheralFault::Undefined { what: low }),
            _ => {
                let what = "the USB attached with no voltage known for VDDUSB";
                Err(PeripheralFault::Unmodelled { what })
            }
        }
    }

    /// Check what an answer to the host needs.
    pub fn answer_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let what = "an answer of the USB with USB_ker_ck not within 0.25% of 48 MHz";
        self.sends_check(ANSWERS, what, cx)
    }

    /// Check what sending as the host needs.
    pub fn host_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let what = "a USB host with USB_ker_ck not within 0.05% of 48 MHz";
        self.sends_check(HOSTS, what, cx)
    }

    /// Check what sending needs, where a clock further off 48 MHz than
    /// `tolerance` in a millisecond is at fault with `what`.
    fn sends_check(
        &self,
        tolerance: Time,
        what: &'static str,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let what = if let Err(why) = self.clock_edge(cx, tolerance) {
            if self.enable().is_some() { why } else { what }
        } else if cx.shared::<Shared>().clocks.range() > 3 {
            "the USB in voltage range 4, in which it has no function"
        } else {
            return self.supply_check(cx);
        };
        Err(PeripheralFault::Undefined { what })
    }

    /// The levels of D+ and D-, as the receivers of full speed see them.
    pub fn levels<R>(&self, cx: Cx<R>) -> [Level; 2] {
        let now = time(cx);
        cx.nets(|nets, _| self.connection.levels(nets, now))
    }

    /// Whether the bus is idle at full speed, at J.
    pub fn is_idle<R>(&self, cx: Cx<R>) -> bool {
        let [dp, dm] = self.levels(cx);
        dp == Level::High && dm != Level::High
    }

    /// Wait for a change of D+ or D-.
    pub async fn changed<R: 'static>(&self, cx: Cx<R>) {
        first([cx.changed(self.pins.dp), cx.changed(self.pins.dm)]).await;
    }
}

/// The net of a signal to the pins, and its driver, which starts at `drive`.
pub fn output_add(signal: &str, drive: Drive, cx: &mut Context) -> (NetId, DriverId) {
    let net = cx.signal(signal);
    let driver = cx.sim.driver_add(net, INTERNAL);
    let now = cx.sim.now();
    cx.sim.nets_mut().drive(driver, drive, now);
    (net, driver)
}

/// The kernel clock, in an oscillator of its own.
#[derive(Clone, Copy, Debug)]
pub struct KernelClock {
    /// Its place in [`Shared::own_clocks`].
    place: usize,
    pub runs: bool,
}

impl KernelClock {
    /// The clock of a peripheral with `phy`, which does not run yet.
    pub fn add(description: &PeripheralDescription, phy: &Phy, cx: &mut Context) -> KernelClock {
        KernelClock { place: cx.own_clock(&description.name, phy.protocol_hz()), runs: false }
    }

    /// Start or stop the clock as RCC gives `phy` one, or say what is wrong
    /// with that.
    pub fn follow(&mut self, phy: &Phy, cx: &mut BusCx) -> Result<(), &'static str> {
        let first = phy.clock_edge(cx, HEARS);
        if first.is_ok() != self.runs {
            match first {
                Ok(first) => {
                    let domain = cx.shared::<Shared>().own_clocks[self.place];
                    let hz = phy.protocol_hz();
                    cx.oscillator_switch(domain, OscillatorSource::Own { hz, first });
                }
                Err(_) => self.stop(cx),
            }
            self.runs = first.is_ok();
        }
        first.map(|_| ())
    }

    pub fn stop(&self, cx: &mut BusCx) {
        let domain = cx.shared::<Shared>().own_clocks[self.place];
        cx.oscillator_stop(domain);
    }
}

/// An interrupt request, which a flag makes from the cycle after the one that
/// it is set in.
#[derive(Clone, Copy, Debug, Default)]
pub struct Request {
    /// What it was before its last change, and the cycle of that.
    before: bool,
    changed_at: u64,
}

impl Request {
    /// Note that the request was `before`, and that what happened at `cycle`
    /// has changed it if it is another `now`.
    pub fn note(&mut self, before: bool, now: bool, cycle: u64) {
        if now != before && self.changed_at != cycle {
            *self = Request { before, changed_at: cycle };
        }
    }

    /// The request at `cycle`, where the flags ask for it `now`. Without its
    /// clock the peripheral has no next cycle.
    pub fn at(self, cycle: u64, now: bool, clock_runs: bool) -> bool {
        if clock_runs && cycle <= self.changed_at { self.before } else { now }
    }
}

// ---- the bus ----

fn time<R>(cx: Cx<R>) -> Time {
    microsim_proto::Context::now(&cx)
}

/// Wait for a write that leaves the registers as `are` says.
pub async fn waits<R>(cx: Cx<R>, are: impl Fn(&R) -> bool) {
    loop {
        let written = cx.written();
        if cx.regs(|regs| are(regs)) {
            return;
        }
        written.await;
    }
}

/// Wait for the next event on the bus, or, with `None`, for a write that leaves
/// the registers as `are` says.
pub async fn next_event<R: Send + 'static>(
    cx: Cx<R>,
    bus: &mut Bus<R>,
    are: impl Fn(&R) -> bool + Send,
) -> Option<Event> {
    let mut event = None;
    {
        let hears = async { event = Some(bus.next_event().await) };
        let either: [Pin<Box<dyn Future<Output = ()> + Send + '_>>; 2] =
            [Box::pin(hears), Box::pin(waits(cx, are))];
        first(either).await;
    }
    event
}

/// The data of a packet.
pub struct Data {
    pub pid: DataPid,
    pub bytes: Vec<u8>,
    /// Its CRC finds no error.
    pub is_intact: bool,
}

/// What comes after a packet.
pub enum Response {
    Nothing,
    /// A packet with an error, which is a finding.
    Broken,
    /// Data, whose CRC may find an error, which is a finding too.
    Data(Data),
    Other(Packet),
}

/// Take the packet that follows the last one.
pub async fn response_receive<R>(
    cx: Cx<R>,
    phy: &Phy,
    bus: &mut Bus<R>,
) -> Result<Response, PeripheralFault> {
    let bytes = match bus.response_bytes_receive().await {
        None => return Ok(Response::Nothing),
        Some(Err(_)) => return Ok(Response::Broken),
        Some(Ok(bytes)) => bytes,
    };
    match Packet::from_bytes_at(bus.speed(), &bytes) {
        Ok(Packet::Data { pid, data }) => {
            Ok(Response::Data(Data { pid, bytes: data, is_intact: true }))
        }
        Ok(packet) => Ok(Response::Other(packet)),
        Err(PacketError::Unmodelled(what)) => Err(PeripheralFault::Unmodelled { what }),
        Err(other) => {
            report(cx, phy, other.describe());
            let pid = data_pid(bytes[0]).filter(|_| other == PacketError::Crc);
            let data = |pid| {
                let bytes = bytes[1..bytes.len() - 2].to_vec();
                Response::Data(Data { pid, bytes, is_intact: false })
            };
            Ok(pid.map_or(Response::Broken, data))
        }
    }
}

/// The PID that `byte` is with its check field, if it is one of data (USB 2.0
/// section 8.3.1, table 8-1).
fn data_pid(byte: u8) -> Option<DataPid> {
    let pid = Pid::from_byte(byte).ok()?;
    let all = [DataPid::Data0, DataPid::Data1, DataPid::Data2, DataPid::MData];
    all.into_iter().find(|data| data.pid() == pid)
}

/// Take the data packet that follows a token, if there is one without an error
/// of its signalling. An error is a finding.
pub async fn data_receive<R>(
    cx: Cx<R>,
    phy: &Phy,
    bus: &mut Bus<R>,
) -> Result<Option<Data>, PeripheralFault> {
    Ok(match response_receive(cx, phy, bus).await? {
        Response::Data(data) => Some(data),
        Response::Other(_) => {
            report(cx, phy, "USB, a packet other than data after a SETUP or OUT token");
            None
        }
        Response::Nothing | Response::Broken => None,
    })
}

/// The PID of a data packet whose toggle is DATA1 if `toggle`.
pub fn pid(toggle: bool) -> DataPid {
    if toggle { DataPid::Data1 } else { DataPid::Data0 }
}

pub async fn handshake<R>(cx: Cx<R>, phy: &Phy, bus: &mut Bus<R>, pid: HandshakePid) {
    send(cx, phy, bus, &Packet::Handshake(pid)).await;
}

/// Send a packet, with NOE low.
pub async fn send<R>(cx: Cx<R>, phy: &Phy, bus: &mut Bus<R>, packet: &Packet) {
    microsim_proto::Context::until(&cx, bus.next_start()).await;
    phy.noe_drive(cx, Drive::Low);
    bus.send(packet).await;
    phy.noe_drive(cx, Drive::High);
}

/// Wake the host, until a write leaves the registers as `are` says.
pub async fn resume_send<R>(cx: Cx<R>, phy: &Phy, bus: &mut Bus<R>, are: impl Fn(&R) -> bool) {
    phy.noe_drive(cx, Drive::Low);
    bus.resume_send_until(waits(cx, are)).await;
    phy.noe_drive(cx, Drive::High);
}

/// Report what the host does against USB 2.0.
pub fn report<R>(cx: Cx<R>, phy: &Phy, by: &'static str) {
    cx.report(Finding::protocol(phy.pins.dp, time(cx), by));
}
