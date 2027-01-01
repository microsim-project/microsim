//! A USB keyboard, at low or full speed, for firmware that is its host.
//!
//! Written from the USB-IF's Device Class Definition for Human Interface
//! Devices, version 1.11 (HID 1.11), and its HID Usage Tables, version 1.7, on
//! top of the USB 2.0 specification of 27 April 2000. It is not the model of a
//! keyboard that one can buy: what the specifications leave to the maker is a
//! choice of the model, and said below.
//!
//! The component is on VBUS: its rails are VBUS and the ground of the cable. A
//! regulator of its own makes the 3.3 V that it drives D+ and D- from. Once it
//! has power, and is plugged in, it pulls up D- at low speed and D+ at full
//! speed, with 1.5 kΩ (USB 2.0 section 7.1.5.1). The host's pull-downs are not
//! its to add.
//!
//! # What is modelled
//!
//! - One interface of the boot subclass, with the keyboard protocol and an
//!   interrupt IN endpoint (HID 1.11 sections 4.2 and 4.3). Its reports are
//!   those of appendix B.1, in the boot and in the report protocol.
//! - The standard requests of USB 2.0 section 9.4, but for Set Descriptor and
//!   Synch Frame, which are optional, and the six of HID 1.11 section 7.2. A
//!   request that it does not have gets a STALL.
//! - The idle rate, by which it repeats a report (section 7.2.4). It is 500 ms
//!   until the host sets it.
//! - More than six keys at once, which it reports as ErrorRollOver (appendix
//!   C).
//! - The LEDs, which the host sets with Set Report.
//!
//! It has no strings and no remote wakeup, and its descriptors say so.
//!
//! # Choices
//!
//! - The vendor is FFFFh and the product 0001h, the sample values of HID 1.11
//!   appendix E.1.
//! - A packet of endpoint 0 is 8 bytes at low speed, the one size that it has
//!   (USB 2.0 section 5.5.3), and 64 at full speed. The interrupt endpoint asks
//!   for a poll every 10 ms.
//! - Each change of the keys is a report of its own. They wait for the host in
//!   order, however many there are.
//! - An IN or OUT to endpoint 0 without a control transfer gets a NAK, and a
//!   token for an endpoint that it does not have, or that it has only once it
//!   is configured, no answer.

use std::collections::VecDeque;
use std::future::pending;
use std::pin::Pin;

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Builder, Signal, Sim, State, TaskCx, Time, first};
use microsim_proto::usb::packet::{DataPid, TokenPid};
use microsim_proto::usb::transaction::{Direction, Function, InReply, OutReply};
pub use microsim_proto::usb::{Connection, Pins, Speed};

#[cfg(test)]
mod tests;

/// The voltage of the signalling: USB 2.0 section 7.1.5.1 has the pull-up of a
/// device on a source of 3.0 V to 3.6 V.
const REGULATED: f64 = 3.3;

/// RPU, 1.5 kΩ ±5% (USB 2.0 section 7.1.5.1).
const PULL_UP: Electrical = Electrical { pull_up: 1_500.0, ..Electrical::PLACEHOLDER };

/// The endpoint of the reports.
const REPORTS: u8 = 1;
/// Its interval, in milliseconds (USB 2.0 section 5.7.4: at low speed 10 to
/// 255).
const INTERVAL: u8 = 10;
/// The length of a report.
const REPORT_LENGTH: u8 = 8;

// The types of descriptors: USB 2.0 table 9-5 and HID 1.11 section 7.1.
const DEVICE: u8 = 1;
const CONFIGURATION: u8 = 2;
const INTERFACE: u8 = 4;
const ENDPOINT: u8 = 5;
const HID: u8 = 0x21;
const REPORT: u8 = 0x22;

/// The report descriptor, item by item that of HID 1.11 appendix B.1.
const REPORT_DESCRIPTOR: [u8; 64] = [
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x06, // Usage (Keyboard)
    0xA1, 0x01, // Collection (Application)
    0x75, 0x01, //   Report Size (1)
    0x95, 0x08, //   Report Count (8)
    0x05, 0x07, //   Usage Page (Key Codes)
    0x19, 0xE0, //   Usage Minimum (224)
    0x29, 0xE7, //   Usage Maximum (231)
    0x15, 0x00, //   Logical Minimum (0)
    0x25, 0x01, //   Logical Maximum (1)
    0x81, 0x02, //   Input (Data, Variable, Absolute): the modifiers
    0x95, 0x01, //   Report Count (1)
    0x75, 0x08, //   Report Size (8)
    0x81, 0x01, //   Input (Constant): reserved
    0x95, 0x05, //   Report Count (5)
    0x75, 0x01, //   Report Size (1)
    0x05, 0x08, //   Usage Page (LEDs)
    0x19, 0x01, //   Usage Minimum (1)
    0x29, 0x05, //   Usage Maximum (5)
    0x91, 0x02, //   Output (Data, Variable, Absolute): the LEDs
    0x95, 0x01, //   Report Count (1)
    0x75, 0x03, //   Report Size (3)
    0x91, 0x01, //   Output (Constant): padding
    0x95, 0x06, //   Report Count (6)
    0x75, 0x08, //   Report Size (8)
    0x15, 0x00, //   Logical Minimum (0)
    0x26, 0xFF, 0x00, // Logical Maximum (255)
    0x05, 0x07, //   Usage Page (Key Codes)
    0x19, 0x00, //   Usage Minimum (0)
    0x29, 0xFF, //   Usage Maximum (255)
    0x81, 0x00, //   Input (Data, Array): the keys
    0xC0, // End Collection
];

/// The HID descriptor (HID 1.11 section 6.2.1), for no country.
const HID_DESCRIPTOR: [u8; 9] =
    [9, HID, 0x11, 0x01, 0, 1, REPORT, REPORT_DESCRIPTOR.len() as u8, 0];

/// The device descriptor (USB 2.0 section 9.6.1).
fn device_descriptor(packet: usize) -> Vec<u8> {
    let ids = [0xFF, 0xFF, 0x01, 0x00, 0x00, 0x01];
    let mut bytes = vec![18, DEVICE, 0x00, 0x02, 0, 0, 0, packet as u8];
    bytes.extend(ids);
    // No strings, and one configuration.
    bytes.extend([0, 0, 0, 1]);
    bytes
}

/// The configuration with its interface, HID and endpoint descriptors (USB 2.0
/// sections 9.6.3, 9.6.5 and 9.6.6).
fn configuration_descriptor() -> Vec<u8> {
    // Powered by the bus, with 100 mA at most.
    let mut bytes = vec![9, CONFIGURATION, 34, 0, 1, 1, 0, 0x80, 50];
    // The HID class, the boot subclass and the keyboard protocol.
    bytes.extend([9, INTERFACE, 0, 0, 1, 3, 1, 1, 0]);
    bytes.extend(HID_DESCRIPTOR);
    // An interrupt endpoint.
    bytes.extend([7, ENDPOINT, 0x80 | REPORTS, 3, REPORT_LENGTH, 0, INTERVAL]);
    bytes
}

/// A report: the modifiers, a reserved byte and up to six keys.
type Report = [u8; REPORT_LENGTH as usize];

/// ErrorRollOver of HID Usage Tables 1.7 section 10: too many keys.
const ROLL_OVER: u8 = 0x01;
/// The LEDs that the output report has (HID 1.11 appendix B.1).
const LEDS: u8 = 0x1F;

/// The idle rate until the host sets one, in steps of 4 ms: "500 milliseconds
/// for keyboards" (HID 1.11 section 7.2.4).
const IDLE: u8 = 125;

/// What the test and the keyboard share.
#[derive(Debug, Default)]
struct Hands {
    is_unplugged: bool,
    /// The report of the keys that are held.
    held: Report,
    /// The reports that the host has not taken yet.
    waiting: VecDeque<Report>,
    /// Those that it has, and when.
    taken: Vec<(Time, Report)>,
    leds: u8,
    is_configured: bool,
}

/// A USB keyboard on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Keyboard {
    hands: State<Hands>,
    plug: Signal,
}

impl Keyboard {
    /// Hold `keys` and the modifiers, and no others, from now on.
    ///
    /// The keys are usages of the HID Usage Tables' Keyboard/Keypad page, such
    /// as 04h for A. `modifiers` has a bit for each of the usages E0h to E7h,
    /// of which bit 1 is the left Shift. Without power, the keyboard misses the
    /// change, but not which keys are held once it has some.
    pub fn hold(&self, sim: &mut Sim, modifiers: u8, keys: &[u8]) {
        let mut report = [0; REPORT_LENGTH as usize];
        report[0] = modifiers;
        match report[2..].get_mut(..keys.len()) {
            Some(places) => places.copy_from_slice(keys),
            None => report[2..].fill(ROLL_OVER),
        }
        sim.with_state(&self.hands, |hands| {
            hands.held = report;
            if !hands.is_unplugged {
                hands.waiting.push_back(report);
            }
        });
    }

    /// Press `key` with the modifiers, and let go of everything again.
    pub fn press(&self, sim: &mut Sim, modifiers: u8, key: u8) {
        self.hold(sim, modifiers, &[key]);
        self.hold(sim, 0, &[]);
    }

    /// The LEDs that are on, of which bit 0 is Num Lock, bit 1 Caps Lock and
    /// bit 2 Scroll Lock (HID 1.11 appendix B.1).
    pub fn leds(&self, sim: &mut Sim) -> u8 {
        sim.with_state(&self.hands, |hands| hands.leds)
    }

    /// Whether the host has configured the keyboard.
    pub fn is_configured(&self, sim: &mut Sim) -> bool {
        sim.with_state(&self.hands, |hands| hands.is_configured)
    }

    /// The reports that the host has taken from the interrupt endpoint since
    /// the last call, each with when it acknowledged it.
    pub fn taken(&self, sim: &mut Sim) -> Vec<(Time, [u8; 8])> {
        sim.with_state(&self.hands, |hands| std::mem::take(&mut hands.taken))
    }

    /// Plug the keyboard in, or unplug it. It is plugged in from the start.
    pub fn plug(&self, sim: &mut Sim, is_in: bool) {
        sim.with_state(&self.hands, |hands| {
            hands.is_unplugged = !is_in;
            if !is_in {
                hands.power_lose();
            }
        });
        sim.raise(self.plug);
    }
}

impl Hands {
    /// Forget what only a keyboard with power knows.
    fn power_lose(&mut self) {
        self.waiting.clear();
        self.leds = 0;
        self.is_configured = false;
    }
}

/// Put a keyboard on the bus. The component has to be on rails: VBUS and its
/// ground.
///
/// # Panics
///
/// If the component has no rails.
pub fn add(sim: &mut Builder, pins: Pins, speed: Speed) -> Keyboard {
    let component = sim.component();
    let Rails { gnd, .. } = sim.rails(component).expect("a keyboard is on VBUS");
    let vcc = sim.net_add("USB keyboard 3V3");
    sim.source_add(vcc, gnd, REGULATED);
    sim.rails_set(component, Rails { vcc, gnd });
    let connection = Connection::new(sim, pins, "a USB keyboard").with_speed(speed);
    let pulled = if speed == Speed::Low { pins.dm } else { pins.dp };
    let pull_up = sim.driver_add(pulled, PULL_UP);

    let hands = sim.state(Hands::default());
    let plug = sim.signal();
    let keyboard = Keyboard { hands: hands.clone(), plug };
    let wires = Wires { connection, pulled, pull_up, speed };
    let on = keyboard.clone();
    sim.powered_spawn(move |cx| run(cx, wires, on.clone()));
    // This is not one of the tasks that end without power.
    sim.spawn(move |cx| async move {
        let mut hands = hands;
        loop {
            cx.while_powered(pending::<()>()).await;
            hands.with(Hands::power_lose);
            cx.power_on().await;
        }
    });
    keyboard
}

/// What the keyboard is connected with.
#[derive(Clone, Copy)]
struct Wires {
    connection: Connection,
    /// The line with the pull-up.
    pulled: NetId,
    pull_up: DriverId,
    speed: Speed,
}

impl Wires {
    /// Whether the line with the pull-up is high, as on an idle bus.
    fn is_idle(&self, cx: TaskCx) -> bool {
        let [dp, dm] = cx.nets(|nets| self.connection.levels(nets, cx.now()));
        (if self.speed == Speed::Low { dm } else { dp }) == Level::High
    }
}

/// The keyboard from the time its power comes on.
async fn run(cx: TaskCx, wires: Wires, keyboard: Keyboard) {
    loop {
        keyboard.plugged(true).await;
        cx.drive(wires.pull_up, Drive::PullUp);
        // What is held already is news to the host.
        keyboard.hands.clone().with(|hands| {
            if hands.held != Report::default() && hands.waiting.is_empty() {
                hands.waiting.push_back(hands.held);
            }
        });
        let hands = keyboard.hands.clone();
        let attached = async move {
            // Both lines are low until then, which is not a reset.
            while !wires.is_idle(cx) {
                cx.changed(wires.pulled).await;
            }
            Logic::new(cx, wires, hands).serve().await;
        };
        {
            let either: [Pin<Box<dyn Future<Output = ()> + Send + '_>>; 2] =
                [Box::pin(keyboard.plugged(false)), Box::pin(attached)];
            first(either).await;
        }
        cx.drive(wires.pull_up, Drive::HighZ);
        wires.connection.release(&cx);
    }
}

impl Keyboard {
    /// Wait until the keyboard is plugged in, or is not.
    async fn plugged(&self, is_in: bool) {
        loop {
            let changed = self.plug.wait();
            if self.hands.get(|hands| hands.is_unplugged) != is_in {
                return;
            }
            changed.await;
        }
    }
}

/// Where a control transfer is.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Control {
    /// There is none.
    Idle,
    /// The data stage of a read: what is left to send. Its status stage, an
    /// OUT, can come at any time.
    Read(Vec<u8>),
    /// The data stage of a write: the request, and the data so far.
    Write([u8; 8], Vec<u8>),
    /// The status stage of a write, after which the request applies.
    Status([u8; 8], Vec<u8>),
    /// The request is one that the keyboard does not have.
    Refused,
}

/// The keyboard's end of the bus.
struct Logic {
    cx: TaskCx,
    function: Function,
    /// The size of a packet of endpoint 0.
    packet: usize,
    hands: State<Hands>,
    control: Control,
    /// The configuration, 0 or 1.
    configuration: u8,
    /// The protocol: 0 is the boot protocol, 1 the report protocol.
    protocol: u8,
    /// The idle rate, in steps of 4 ms, or 0 for none.
    idle: u8,
    /// The last report, when it was, and when it is due again.
    last: Report,
    last_at: Time,
    due: Option<Time>,
    /// Whether the interrupt endpoint is halted.
    is_halted: bool,
}

// The requests: USB 2.0 table 9-4 and HID 1.11 section 7.2.
const GET_STATUS: u8 = 0;
const CLEAR_FEATURE: u8 = 1;
const SET_FEATURE: u8 = 3;
const SET_ADDRESS: u8 = 5;
const GET_DESCRIPTOR: u8 = 6;
const GET_CONFIGURATION: u8 = 8;
const SET_CONFIGURATION: u8 = 9;
const GET_INTERFACE: u8 = 10;
const SET_INTERFACE: u8 = 11;
const GET_REPORT: u8 = 1;
const GET_IDLE: u8 = 2;
const GET_PROTOCOL: u8 = 3;
const SET_REPORT: u8 = 9;
const SET_IDLE: u8 = 10;
const SET_PROTOCOL: u8 = 11;

// bmRequestType: the direction, the type and the recipient (USB 2.0 table 9-2).
const TO_DEVICE: u8 = 0x00;
const TO_INTERFACE: u8 = 0x01;
const TO_ENDPOINT: u8 = 0x02;
const FROM_DEVICE: u8 = 0x80;
const FROM_INTERFACE: u8 = 0x81;
const FROM_ENDPOINT: u8 = 0x82;
const CLASS_TO_INTERFACE: u8 = 0x21;
const CLASS_FROM_INTERFACE: u8 = 0xA1;

/// The types of reports, in the high byte of wValue (HID 1.11 section 7.2.1).
const INPUT: u8 = 1;
const OUTPUT: u8 = 2;

/// The index of the interrupt endpoint in a request.
const REPORTS_INDEX: u8 = 0x80 | REPORTS;

impl Logic {
    fn new(cx: TaskCx, wires: Wires, hands: State<Hands>) -> Logic {
        Logic {
            cx,
            function: Function::connect(cx, wires.connection),
            packet: if wires.speed == Speed::Low { 8 } else { 64 },
            hands,
            control: Control::Idle,
            configuration: 0,
            protocol: 1,
            idle: IDLE,
            last: Report::default(),
            last_at: cx.now(),
            due: None,
            is_halted: false,
        }
    }

    /// Answer the host, for ever.
    async fn serve(&mut self) {
        loop {
            match self.function.token().await {
                // The function is back at address 0 by itself (USB 2.0 section
                // 9.1.1.4).
                Err(_) => {
                    self.control = Control::Idle;
                    self.protocol = 1;
                    self.idle = IDLE;
                    self.configuration_set(0);
                }
                Ok((TokenPid::Setup, 0)) => {
                    if let Some(request) = self.function.setup(0).await {
                        let request = request.try_into();
                        self.control = request.map_or(Control::Refused, |it| self.requested(it));
                    }
                }
                Ok((TokenPid::In, 0)) => self.control_in().await,
                Ok((TokenPid::Out, 0)) => self.control_out().await,
                Ok((TokenPid::In, REPORTS)) if self.configuration != 0 => self.report().await,
                Ok(_) => {}
            }
        }
    }

    async fn control_in(&mut self) {
        match self.control.clone() {
            Control::Idle | Control::Write(..) => {
                self.function.r#in(0, InReply::Nak).await;
            }
            Control::Read(mut data) => {
                let rest = data.split_off(data.len().min(self.packet));
                if self.function.r#in(0, InReply::Data(data)).await {
                    self.control = Control::Read(rest);
                }
            }
            Control::Status(request, data) => {
                if self.function.r#in(0, InReply::Data(vec![])).await {
                    self.control = Control::Idle;
                    self.apply(request, &data);
                }
            }
            Control::Refused => {
                self.function.r#in(0, InReply::Stall).await;
            }
        }
    }

    async fn control_out(&mut self) {
        let reply = match self.control {
            Control::Read(_) | Control::Write(..) => OutReply::Accept,
            Control::Idle | Control::Status(..) => OutReply::Nak,
            Control::Refused => OutReply::Stall,
        };
        let Some(data) = self.function.out(0, reply).await else { return };
        match &mut self.control {
            Control::Write(request, sofar) => {
                sofar.extend(data);
                if sofar.len() >= length(*request) {
                    self.control = Control::Status(*request, std::mem::take(sofar));
                }
            }
            _ => self.control = Control::Idle,
        }
    }

    /// What a request starts.
    fn requested(&self, request: [u8; 8]) -> Control {
        let is_read = request[0] & FROM_DEVICE != 0;
        match self.answer(request) {
            None => Control::Refused,
            Some(mut data) if is_read => {
                data.truncate(length(request));
                Control::Read(data)
            }
            Some(_) if length(request) == 0 => Control::Status(request, vec![]),
            Some(_) => Control::Write(request, vec![]),
        }
    }

    /// The data that answers a request, none for a write. Returns `None` if the
    /// keyboard does not have the request.
    fn answer(&self, request: [u8; 8]) -> Option<Vec<u8>> {
        let [kind, code, value, value_high, index, ..] = request;
        let is_configured = self.configuration != 0;
        let has_interface = is_configured && index == 0;
        let data = match (kind, code) {
            // Powered by the bus, without remote wakeup.
            (FROM_DEVICE, GET_STATUS) => vec![0, 0],
            (FROM_INTERFACE, GET_STATUS) if has_interface => vec![0, 0],
            (FROM_ENDPOINT, GET_STATUS) if index & 0x7F == 0 => vec![0, 0],
            (FROM_ENDPOINT, GET_STATUS) if is_configured && index == REPORTS_INDEX => {
                vec![self.is_halted.into(), 0]
            }
            (FROM_DEVICE, GET_DESCRIPTOR) => match value_high {
                DEVICE => device_descriptor(self.packet),
                CONFIGURATION if value == 0 => configuration_descriptor(),
                _ => return None,
            },
            (FROM_INTERFACE, GET_DESCRIPTOR) if index == 0 => match value_high {
                HID => HID_DESCRIPTOR.to_vec(),
                REPORT => REPORT_DESCRIPTOR.to_vec(),
                _ => return None,
            },
            (FROM_DEVICE, GET_CONFIGURATION) => vec![self.configuration],
            (FROM_INTERFACE, GET_INTERFACE) if has_interface => vec![0],
            (CLASS_FROM_INTERFACE, GET_REPORT) if has_interface => match value_high {
                INPUT => self.hands.get(|hands| hands.held.to_vec()),
                OUTPUT => vec![self.hands.get(|hands| hands.leds)],
                _ => return None,
            },
            (CLASS_FROM_INTERFACE, GET_IDLE) if has_interface => vec![self.idle],
            (CLASS_FROM_INTERFACE, GET_PROTOCOL) if has_interface => vec![self.protocol],
            (TO_DEVICE, SET_ADDRESS) => vec![],
            (TO_DEVICE, SET_CONFIGURATION) if value <= 1 => vec![],
            (TO_INTERFACE, SET_INTERFACE) if has_interface && value == 0 => vec![],
            // ENDPOINT_HALT, the one feature that there is (USB 2.0 table 9-6).
            (TO_ENDPOINT, CLEAR_FEATURE | SET_FEATURE)
                if is_configured && value == 0 && index == REPORTS_INDEX =>
            {
                vec![]
            }
            (CLASS_TO_INTERFACE, SET_REPORT) if has_interface && value_high == OUTPUT => vec![],
            (CLASS_TO_INTERFACE, SET_IDLE) if has_interface => vec![],
            (CLASS_TO_INTERFACE, SET_PROTOCOL) if has_interface && value <= 1 => vec![],
            _ => return None,
        };
        Some(data)
    }

    /// Do what a write asked for, after its status stage.
    fn apply(&mut self, request: [u8; 8], data: &[u8]) {
        let [kind, code, value, value_high, ..] = request;
        match (kind, code) {
            (TO_DEVICE, SET_ADDRESS) => self.function.address_set(value),
            (TO_DEVICE, SET_CONFIGURATION) => self.configuration_set(value),
            (TO_INTERFACE, SET_INTERFACE) | (TO_ENDPOINT, CLEAR_FEATURE) => self.endpoint_reset(),
            (TO_ENDPOINT, SET_FEATURE) => self.is_halted = true,
            (CLASS_TO_INTERFACE, SET_REPORT) => {
                let leds = data.first().copied().unwrap_or_default() & LEDS;
                self.hands.with(|hands| hands.leds = leds);
            }
            (CLASS_TO_INTERFACE, SET_IDLE) => self.idle_set(value_high),
            (CLASS_TO_INTERFACE, SET_PROTOCOL) => self.protocol = value,
            _ => unreachable!("the other writes were refused"),
        }
    }

    fn configuration_set(&mut self, configuration: u8) {
        self.configuration = configuration;
        self.hands.with(|hands| hands.is_configured = configuration != 0);
        self.last_at = self.cx.now();
        self.due = self.idle_end(self.idle);
        self.endpoint_reset();
    }

    /// The interrupt endpoint is not halted, and its toggle is DATA0 (USB 2.0
    /// sections 9.1.1.5 and 9.4.5).
    fn endpoint_reset(&mut self) {
        self.is_halted = false;
        self.function.toggle_set(REPORTS, Direction::In, DataPid::Data0);
    }

    /// When the last report is due again at an idle rate of `idle`.
    fn idle_end(&self, idle: u8) -> Option<Time> {
        (idle != 0).then(|| self.last_at + Time::from_ms(4) * u64::from(idle))
    }

    /// "A new request will be executed as if it were issued immediately after
    /// the last report, if the new request is received at least 4 milliseconds
    /// before the end of the currently executing period." Later than that, it
    /// "will have no effect until after the report" (HID 1.11 section 7.2.4).
    fn idle_set(&mut self, idle: u8) {
        self.idle = idle;
        let is_late = self.due.is_some_and(|due| self.cx.now() + Time::from_ms(4) > due);
        if !is_late {
            self.due = self.idle_end(idle);
        }
    }

    /// Answer a poll of the interrupt endpoint: with the next change of the
    /// keys, or with the last report if it is due again.
    async fn report(&mut self) {
        let change = self.hands.get(|hands| hands.waiting.front().copied());
        let is_due = self.due.is_some_and(|due| due <= self.cx.now());
        let reply = match change {
            _ if self.is_halted => InReply::Stall,
            Some(report) => InReply::Data(report.to_vec()),
            None if is_due => InReply::Data(self.last.to_vec()),
            None => InReply::Nak,
        };
        if !self.function.r#in(REPORTS, reply).await {
            return;
        }
        let (now, last) = (self.cx.now(), change.unwrap_or(self.last));
        self.hands.with(|hands| {
            if change.is_some() {
                hands.waiting.pop_front();
            }
            hands.taken.push((now, last));
        });
        (self.last, self.last_at) = (last, now);
        self.due = self.idle_end(self.idle);
    }
}

/// wLength of a request.
fn length(request: [u8; 8]) -> usize {
    usize::from(u16::from_le_bytes([request[6], request[7]]))
}
