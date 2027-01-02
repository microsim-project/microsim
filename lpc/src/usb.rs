//! USB0 and USB1, the full-speed and the high-speed USB device controller:
//! UM11126 rev 2.8 chapters 40 and 43.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]) on a clock of
//! 48 MHz, that of USB0 by USB0CLKSEL and USB0CLKDIV and that of USB1 from its
//! PHY, [`crate::usbphy`]. The registers are here, and what happens on D+ and
//! D- is in [`bus`]. The device is attached, with its pull-up on D+, while DCON
//! is set and VBUS_DEBOUNCED is. It needs DEV_ENABLE in PORTMODE of the host
//! controller, the power of the PHY and the clock then, and is a fault without
//! them.
//!
//! What the two do differently is in their [`Kind`]. The quotes are from the
//! chapter of USB0 where that of USB1 says the same.
//!
//! # High speed
//!
//! USB1 works at full speed, as it does on a full-speed host, the only one that
//! there is here. The K chirp with which it asks for high speed during a bus
//! reset is left out. A full-speed host does not answer it (USB 2.0 section
//! 7.1.7.5). Speed of DEVCMDSTAT gets to full speed with the reset. Table 818
//! has it 0 until then, where table 819 has it full speed from the start.
// TODO: read it on hardware.
//!
//! Of the errata (ES_LPC55S6x rev 2.9 section 3), USB.5 is modelled: "the
//! device controller always writes 8 bytes" of an OUT, so that up to seven
//! bytes behind a packet change too. Here they get zeros. USB.2, the current of
//! the PHY in suspend, and USB.3, USB.4 and USB.6, for hubs and high speed,
//! have nothing to show here.
// TODO: measure on hardware what they get, and whether they do at full speed.
//!
//! # Endpoints
//!
//! What an endpoint does with a token is in the endpoint list, in the RAM at
//! EPLISTSTART: a word for each buffer, with the buffer's address, the bytes
//! that it has left, NBytes, and the bits Active, Disabled, Stall and Toggle
//! Reset (table 763). The controller reads the word as the token comes, and
//! writes it back after a packet. It takes no time for that, and for the data.
//!
//! An endpoint clears Active as NBytes gets to 0, or after a packet of less
//! than 64 bytes, and sets its bit of INTSTAT. Endpoint 0 is not the same: "the
//! hardware will not clear the ACTIVE bit after transfer is done". The manual
//! does not say how it answers a token until the program has cleared it. Its
//! flowcharts, figures 149 and 150, have Stall set along with Active for the
//! last packet, which would do nothing if Active still counted. So here an
//! endpoint 0 whose word is as the controller left it answers as if Active was
//! clear, with STALL or NAK. TinyUSB's driver clears it as it takes the
//! interrupt.
// TODO: measure that on hardware. A program that writes the very word that the
// controller left, for an empty packet after one of 64 bytes whose buffer ends
// where that of the empty one starts, gets NAKs here for good.
//!
//! # Address
//!
//! "When receiving a SetAddress control request from the USB host, the software
//! must program the new address before completing the status phase" (table
//! 751), which still has the old address. So DEV_ADDR counts from the next IN
//! on that the host acknowledges on endpoint 0. After a bus reset it is 0 at
//! once.
// TODO: measure on hardware that no other packet has the address change.
//!
//! # Memory
//!
//! A program that changes a word during a packet has its change overwritten, as
//! section 40.8.3 warns of. That is a finding.
//!
//! An isochronous endpoint takes any packet for a short one, and so does an
//! interrupt endpoint of USB1 that is not in rate feedback mode. An IN to an
//! isochronous one that is not active gets an empty packet, and an OUT is
//! ignored, which only table 830 says, for USB1.
// TODO: measure that on USB0.
//!
//! EPSKIP sets the bit of INTSTAT only for an endpoint that was active, by
//! table 756. Table 759 can be read as if it always did.
// TODO: measure on hardware which it is.
//!
//! # Events
//!
//! FRAME_INT comes with each SOF. By table 759 it "is set to 1 every
//! millisecond when the VBUSDebounced bit and the DCON bit are set".
// TODO: measure on hardware whether it comes without SOFs too.
//!
//! DSUS is set after 3 ms without activity. A write of 0 to it wakes the host:
//! the controller drives K, for [`DRIVES_K`]. "Writing a 1 never has an
//! effect", so that a program that sets another bit does not do so by accident.
// TODO: measure on hardware how long it drives K, for which the manual has no
// time, and whether it waits for the 5 ms of idle bus of USB 2.0 section
// 7.1.7.7. Here it does not, and the host reports it.
//!
//! INFO of USB0 has the revision 0x0106 of table 750. Table 752 has 0x0501.
// TODO: read it on hardware.
//!
//! USB1_VBUS is a pin that takes 5 V. The threshold is that of VBUS_VALID after
//! reset, 4.4 V by table 854. The data sheet's table 47 has 4.192 V as the
//! least.
//!
//! # Clock
//!
//! A controller hears the host with a clock some percent from 48 MHz, so that
//! the FRO can be adjusted to it (USBCLKADJ of ANACTRL). Its answers are a
//! finding if the clock is more than 0.25 % off, by USB 2.0 section 7.1.11, and
//! are given at exactly 48 MHz.
//!
//! Not modelled, and faults: link power management, a packet that is longer
//! than what NBytes has left, or than the 64 bytes of an endpoint that is not
//! isochronous, the test modes of USB1, and the functions FRAME and LEDN of
//! pins. NEEDCLK, for waking the chip from deep sleep, has no model, and
//! FORCE_NEEDCLK does nothing. DATABUFSTART of USB1 is not in the manual, but
//! in NXP's SVD, which has it as 0x4100_0000 after reset. It takes only
//! addresses in the 4 MB that the USB RAM is in, of which it leaves out the low
//! 22 bits as that of USB0 does (table 754): NXP's and TinyUSB's drivers write
//! 0x4000_0000, and that of the Solo 2, `lpc55-hal`, 0x4010_0000.
// TODO: read it on hardware after such writes.

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Signal};
use microsim_core::sim::net::{DriverId, Electrical, InputId, Level, NetId};
use microsim_core::sim::{self, Time};
use microsim_core::units::Voltage;
use microsim_proto::usb::{Connection, Pins};

use crate::bus::{Block, Bus, Modelled, Refused};
use crate::clocks::{Function, RESERVED, USB_HZ};
use crate::pads::{LineId, line_doubt};
use crate::pmc::{PDEN_USBFSPHY, PDEN_USBHSPHY};
use crate::power::LowPower;
use crate::syscon::Gate;
use crate::{Shared, anactrl};

mod bus;

pub(crate) use bus::run;

const DEVCMDSTAT: u32 = 0x00;
const INFO: u32 = 0x04;
const EPLISTSTART: u32 = 0x08;
const DATABUFSTART: u32 = 0x0C;
const LPM: u32 = 0x10;
const EPSKIP: u32 = 0x14;
const EPINUSE: u32 = 0x18;
const EPBUFCFG: u32 = 0x1C;
const INTSTAT: u32 = 0x20;
const INTEN: u32 = 0x24;
const INTSETSTAT: u32 = 0x28;
const EPTOGGLE: u32 = 0x34;

/// Tables 750 and 818, with what INFO resets to.
const fn registers(info: u32) -> [Modelled; 11] {
    [
        Modelled { name: "DEVCMDSTAT", offset: DEVCMDSTAT, reset: Some(LPM_SUP) },
        Modelled { name: "INFO", offset: INFO, reset: Some(info) },
        Modelled { name: "EPLISTSTART", offset: EPLISTSTART, reset: Some(0) },
        Modelled { name: "LPM", offset: LPM, reset: Some(0) },
        Modelled { name: "EPSKIP", offset: EPSKIP, reset: Some(0) },
        Modelled { name: "EPINUSE", offset: EPINUSE, reset: Some(0) },
        Modelled { name: "EPBUFCFG", offset: EPBUFCFG, reset: Some(0) },
        Modelled { name: "INTSTAT", offset: INTSTAT, reset: Some(0) },
        Modelled { name: "INTEN", offset: INTEN, reset: Some(0) },
        Modelled { name: "INTSETSTAT", offset: INTSETSTAT, reset: Some(0) },
        Modelled { name: "EPTOGGLE", offset: EPTOGGLE, reset: Some(0) },
    ]
}

/// The one that only table 750 has.
pub(crate) const BUFFERS: &[Modelled] =
    &[Modelled { name: "DATABUFSTART", offset: DATABUFSTART, reset: Some(0) }];

/// What a controller has of its own.
pub(crate) struct Kind {
    pub name: &'static str,
    pub registers: [Modelled; 11],
    pub function: Function,
    /// It is USB1.
    is_high_speed: bool,
    /// The endpoints, of two directions each (tables 748 and 816).
    endpoints: usize,
    /// The bits of DEVCMDSTAT that a write sets and clears.
    held: u32,
    /// What INFO has above ERR_CODE.
    revision: u32,
    /// Where NBytes of a word is, and how much of it there is, and the same of
    /// the offset (tables 763 and 830).
    nbytes_at: u32,
    nbytes: u32,
    offset: u32,
    /// "The minimum frequency of the CPU clock" for packets, and what a slower
    /// one is (sections 40.4.7 and 43.3).
    least_system_hz: u64,
    too_slow: &'static str,
    /// The finding of a bit rate that is off.
    rate: &'static str,
}

pub(crate) static USB0: Kind = Kind {
    name: "USB0",
    registers: registers(0x0106_0000),
    function: Function::Usb0,
    is_high_speed: false,
    endpoints: 5,
    held: HELD,
    revision: 0x0106_0000,
    nbytes_at: 16,
    nbytes: 0x3FF,
    offset: 0xFFFF,
    least_system_hz: 12_000_000,
    too_slow: "USB0 at work with a system clock below 12 MHz",
    rate: "USB TFDRATE, the full-speed data rate, by the clock of USB0",
};

pub(crate) static USB1: Kind = Kind {
    name: "USB1",
    registers: registers(0x0200_0000),
    function: Function::Usb1,
    is_high_speed: true,
    endpoints: 6,
    held: HELD | FORCE_VBUS | FORCE_FS,
    revision: 0x0200_0000,
    nbytes_at: 11,
    nbytes: 0x7FFF,
    offset: 0x7FF,
    least_system_hz: 60_000_000,
    too_slow: "USB1 at work with a system clock below 60 MHz",
    rate: "USB TFDRATE, the full-speed data rate, by the clock of USB1",
};

impl Kind {
    /// The bits of the endpoints in the registers that have one for each
    /// direction: OUT in the even ones and IN in the odd ones.
    fn physical(&self) -> u32 {
        (1 << (2 * self.endpoints)) - 1
    }

    /// Those of the endpoints with two buffers.
    fn double(&self) -> u32 {
        self.physical() & !3
    }
}

/// DEVCMDSTAT (tables 751 and 819).
const DEV_ADDR: u32 = 0x7F;
const DEV_EN: u32 = 1 << 7;
const SETUP: u32 = 1 << 8;
const FORCE_NEEDCLK: u32 = 1 << 9;
const FORCE_VBUS: u32 = 1 << 10;
const LPM_SUP: u32 = 1 << 11;
const INTONNAK_AO: u32 = 1 << 12;
const INTONNAK_CO: u32 = 1 << 14;
/// INTONNAK_AO, INTONNAK_AI, INTONNAK_CO and INTONNAK_CI.
const INTONNAK: u32 = 0xF << 12;
const DCON: u32 = 1 << 16;
const DSUS: u32 = 1 << 17;
const LPM_SUS: u32 = 1 << 19;
const LPM_REWP: u32 = 1 << 20;
const FORCE_FS: u32 = 1 << 21;
const SPEED: u32 = 3 << 22;
const FULL_SPEED: u32 = 1 << 22;
const DCON_C: u32 = 1 << 24;
const DSUS_C: u32 = 1 << 25;
const DRES_C: u32 = 1 << 26;
const VBUS_DEBOUNCED: u32 = 1 << 28;
/// The bits that a write sets and clears in both, and those that writing a 1
/// clears.
const HELD: u32 = DEV_ADDR | DEV_EN | FORCE_NEEDCLK | LPM_SUP | INTONNAK | DCON;
const CLEARED: u32 = SETUP | DCON_C | DSUS_C | DRES_C;
/// Those that it does not change.
const STATUS: u32 = DSUS | LPM_SUS | LPM_REWP | VBUS_DEBOUNCED;

/// INFO (tables 752 and 820).
const FRAME_NR: u32 = 0x7FF;
const ERR_CODE_AT: u32 = 11;

/// ERR_CODE, but for those of errors that the model does not see.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
enum Error {
    None = 0x0,
    PidEncoding = 0x1,
    PacketUnexpected = 0x3,
    TokenCrc = 0x4,
    DataCrc = 0x5,
    TimeOut = 0x6,
    TruncatedEop = 0x8,
    Nak = 0x9,
    Stall = 0xA,
    Empty = 0xC,
    BitStuff = 0xD,
    Sync = 0xE,
    WrongToggle = 0xF,
}

/// EPSKIP, which has bits for an endpoint that USB0 has not (table 756).
const SKIP: u32 = 0xFFF;
/// INTSTAT (tables 759 and 826).
const FRAME_INT: u32 = 1 << 30;
const DEV_INT: u32 = 1 << 31;

/// The USB RAM, which has the list and the buffers of USB1: "Bits 31:20 are
/// hard coded to 0x401" (section 43.6.3).
const USB_RAM: u32 = 0x4010_0000;
/// DATABUFSTART of USB1 after reset, by the SVD.
const BUFFERS_RESET: u32 = 0x4100_0000;
/// The bits of DATABUFSTART: "the location resides on a 4 MB boundary" (section
/// 40.7.4).
const BUFFERS_PAGE: u32 = 0xFFC0_0000;
/// The only 4 MB for DATABUFSTART of USB1 that have a model.
const USB_RAM_REGION: u32 = 0x4000_0000;
/// The voltage of VBUS that USB1 takes for a supply.
const VBUS_VALID: Voltage = Voltage::from_mv(4400);

/// "It drops to 0 if VBUS is low for at least 3 ms" (table 751).
const VBUS_DROPS: Time = Time::from_ms(3);
/// How long a remote wake-up lasts, of the 1 to 15 ms of USB 2.0 section
/// 7.1.7.7.
const DRIVES_K: Time = Time::from_ms(5);
/// TFDRATE, how far the bit rate may be off, as a part of it: 0.25 % (USB 2.0
/// section 7.1.11).
const RATE: u64 = 400;

/// "an internal 1.5 KOhm pull-up resistor" (section 40.4.3).
const PULL_UP: Electrical = Electrical { pull_up: 1500.0, ..Electrical::PLACEHOLDER };

/// What the controller is wired to on the board.
#[derive(Clone, Copy)]
pub(crate) struct Wires {
    pins: Pins,
    connection: Connection,
    pull_up: DriverId,
    /// What tells USB1 that its supply is there.
    vbus: Option<InputId>,
}

impl Wires {
    /// On the nets `dp` and `dm`.
    pub fn new(sim: &mut sim::Builder, dp: NetId, dm: NetId, name: &'static str) -> Wires {
        let pins = Pins { dp, dm };
        let connection = Connection::new(sim, pins, name);
        Wires { pins, connection, pull_up: sim.driver_add(dp, PULL_UP), vbus: None }
    }

    /// The same with the supply on the net `vbus`, against `gnd`.
    pub fn supplied(self, sim: &mut sim::Builder, vbus: NetId, gnd: NetId) -> Wires {
        Wires { vbus: Some(sim.crossing_add(vbus, gnd, VBUS_VALID)), ..self }
    }
}

/// The registers, and what is behind them.
#[derive(Clone)]
struct State {
    kind: &'static Kind,
    /// The bits `held` and [`CLEARED`] of DEVCMDSTAT, DSUS and Speed.
    devcmdstat: u32,
    /// The address that the device has on the bus.
    address: u8,
    /// VBUS_DEBOUNCED, and when the supply went low since.
    vbus: bool,
    vbus_low_since: Option<Time>,
    frame: u32,
    error: Error,
    list: u32,
    /// DATABUFSTART.
    buffers: u32,
    skip: u32,
    in_use: u32,
    double: u32,
    interrupts: u32,
    enabled: u32,
    toggles: u32,
    /// The words that endpoint 0 has after a transfer, OUT and IN, for as long
    /// as the program has not written others.
    done: [Option<u32>; 2],
    /// The program wakes the host.
    wakes: bool,
    /// The last SOF came a frame ago or so.
    has_frame: bool,
    /// The clock's rate was reported.
    is_reported: bool,
}

impl State {
    /// As after reset.
    fn new(kind: &'static Kind) -> State {
        State {
            kind,
            devcmdstat: LPM_SUP,
            address: 0,
            vbus: false,
            vbus_low_since: None,
            frame: 0,
            error: Error::None,
            list: 0,
            buffers: if kind.is_high_speed { BUFFERS_RESET } else { 0 },
            skip: 0,
            in_use: 0,
            double: 0,
            interrupts: 0,
            enabled: 0,
            toggles: 0,
            done: [None; 2],
            wakes: false,
            has_frame: false,
            is_reported: false,
        }
    }

    /// The address of the endpoint list.
    fn list(&self) -> u32 {
        if self.kind.is_high_speed { USB_RAM | self.list } else { self.list }
    }

    /// Where the buffers are, which the words have offsets from.
    fn buffers(&self) -> u32 {
        if self.kind.is_high_speed { USB_RAM } else { self.buffers }
    }

    /// The pull-up is on.
    fn is_attached(&self) -> bool {
        self.vbus && self.devcmdstat & DCON != 0
    }

    /// Set bits of DEVCMDSTAT that say that something changed.
    fn change(&mut self, bits: u32) {
        self.devcmdstat |= bits;
        self.interrupts |= DEV_INT;
    }

    /// There is something on the bus, or the device has left it.
    fn suspend_end(&mut self) {
        self.wakes = false;
        if self.devcmdstat & DSUS != 0 {
            self.devcmdstat &= !DSUS;
            self.change(DSUS_C);
        }
    }

    fn bus_reset(&mut self) {
        self.suspend_end();
        self.devcmdstat &= !(DEV_ADDR | SPEED);
        self.devcmdstat |= if self.kind.is_high_speed { FULL_SPEED } else { 0 };
        (self.address, self.toggles, self.done) = (0, 0, [None; 2]);
        self.has_frame = false;
        self.change(DRES_C);
    }

    /// Whether the device answers tokens to `address`.
    fn has_address(&self, address: u8) -> bool {
        self.devcmdstat & DEV_EN != 0 && self.address == address
    }

    /// An endpoint answered with NAK, whose bit in the registers is `number`.
    fn nak(&mut self, number: usize) {
        self.error = Error::Nak;
        let first = if number < 2 { INTONNAK_CO } else { INTONNAK_AO };
        if self.devcmdstat & first << (number % 2) != 0 {
            self.interrupts |= 1 << number;
        }
    }
}

pub(crate) struct Usb {
    irq: u32,
    /// The address of ANACTRL, which has the FRO.
    analog: u32,
    gate: Gate,
    /// The net of the line USB0_VBUS, or of the pad USB1_VBUS.
    vbus: NetId,
    /// None in a package without the pins.
    wires: Option<Wires>,
    state: State,
}

impl Clone for Usb {
    fn clone(&self) -> Usb {
        Usb { state: self.state.clone(), ..*self }
    }
}

impl Usb {
    /// The controller of `kind`, whose supply is on `vbus`.
    pub fn new(
        kind: &'static Kind,
        irq: u32,
        analog: u32,
        gate: Gate,
        vbus: NetId,
        wires: Option<Wires>,
    ) -> Usb {
        Usb { irq, analog, gate, vbus, wires, state: State::new(kind) }
    }

    /// The host supplies the bus. USB1_VBUS "can be left unconnected" (data
    /// sheet table 5).
    fn has_vbus(&self, cx: &BusCx) -> bool {
        if !self.state.kind.is_high_speed {
            return cx.nets.level(self.vbus) == Level::High;
        }
        let crossing = self.wires.and_then(|wires| wires.vbus);
        let is_there = crossing.is_some_and(|input| cx.nets.reading(input) == Level::High);
        is_there || self.state.devcmdstat & FORCE_VBUS != 0
    }

    /// Have VBUS_DEBOUNCED follow the pin. Returns when it drops, if nothing
    /// changes until then.
    fn vbus_follow(&mut self, cx: &BusCx) -> Option<Time> {
        let (now, has_vbus, state) = (cx.time(), self.has_vbus(cx), &mut self.state);
        if has_vbus {
            (state.vbus, state.vbus_low_since) = (true, None);
        }
        if !state.vbus || has_vbus {
            return None;
        }
        let drops_at = *state.vbus_low_since.get_or_insert(now) + VBUS_DROPS;
        if now < drops_at {
            return Some(drops_at);
        }
        // "The connect change bit is set when the pull-up resistor of the
        // device is disconnected because VBUS disappeared."
        if state.is_attached() {
            state.change(DCON_C);
        }
        (state.vbus, state.vbus_low_since) = (false, None);
        None
    }

    /// Check what the device needs to be attached.
    fn attached_check(&self, cx: &BusCx) -> Result<(), &'static str> {
        let Shared { clocks, ports, .. } = cx.shared::<Shared>();
        let has_clock = clocks.usb_deviation(self.state.kind.function, cx.time()).is_some();
        if self.wires.is_none() {
            return Err("a USB device attached in a package without its pins");
        }
        if self.state.kind.is_high_speed {
            if !ports.is_usb1_device() {
                return Err("USB1 attached as a device without DEV_ENABLE in PORTMODE of USBHSH");
            }
            let is_powered = clocks.powered_down & PDEN_USBHSPHY == 0 && !ports.is_phy_down();
            if !is_powered || !clocks.phy.is_powered() {
                return Err("USB1 attached without power for its PHY (PDRUNCFG0, PWD of USBPHY \
                            and PORTMODE of USBHSH)");
            }
            if !has_clock {
                return Err("USB1 attached without a clock of 48 MHz from its PHY (PLL_SIC and \
                            CTRL of USBPHY, and XO32M_CTRL)");
            }
            return Ok(());
        }
        if !ports.is_usb0_device() {
            return Err("USB0 attached as a device without DEV_ENABLE in PORTMODE of USBFSH");
        }
        if clocks.powered_down & PDEN_USBFSPHY != 0 {
            return Err("USB0 attached without power for its PHY (PDRUNCFG0)");
        }
        if !has_clock {
            return Err("USB0 attached without a clock of 48 MHz (USB0CLKSEL and USB0CLKDIV)");
        }
        Ok(())
    }

    /// Check what it needs to answer the host, and report a clock that is too
    /// far off.
    fn answer_check(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.attached_check(cx)?;
        let (now, shared) = (cx.time(), cx.shared::<Shared>());
        self.gate.check(&shared.gates)?;
        let (kind, system) = (self.state.kind, shared.clocks.system(now)?);
        if system.nominal_hz < kind.least_system_hz {
            return Err(kind.too_slow);
        }
        let deviation = shared.clocks.usb_deviation(kind.function, now);
        let is_off = deviation.is_none_or(|off| off > USB_HZ / RATE);
        if let Some(wires) = self.wires
            && is_off
            && !std::mem::replace(&mut self.state.is_reported, true)
        {
            cx.report(Finding::protocol(wires.pins.dp, now, kind.rate));
        }
        self.state.is_reported &= is_off;
        Ok(())
    }

    /// A SOF with the number `frame`.
    fn frame_start(&mut self, frame: u16, cx: &mut BusCx) {
        let state = &mut self.state;
        state.frame = u32::from(frame) & FRAME_NR;
        state.interrupts |= FRAME_INT;
        // The FRO is adjusted to USB0 only (section 4.5.55).
        if std::mem::replace(&mut state.has_frame, true) && !state.kind.is_high_speed {
            cx.peripheral_signal(self.analog, Signal { number: anactrl::FRAME, data: [0; 2] });
        }
    }

    fn command_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let state = &mut self.state;
        let held = state.kind.held;
        let speed = if state.kind.is_high_speed { SPEED } else { 0 };
        if value & !(held | CLEARED | STATUS | speed) != 0 {
            return Err(Refused::Unmodelled("a test mode or a reserved bit of DEVCMDSTAT"));
        }
        let was_attached = state.is_attached();
        let is_waking = value & DSUS == 0 && state.devcmdstat & DSUS != 0;
        state.devcmdstat &= !(held | value & CLEARED);
        state.devcmdstat |= value & held;
        // "This will only happen when the device is connected."
        if is_waking && value & DCON != 0 {
            state.suspend_end();
            state.wakes = true;
        }
        if value & DCON != 0 && !was_attached && !state.kind.is_high_speed {
            line_doubt(cx, LineId::USB0_VBUS, "USB0_VBUS");
        }
        if !was_attached && self.state.is_attached() {
            self.attached_check(cx).map_err(Refused::Unmodelled)?;
        }
        Ok(())
    }

    fn register_read(&self, offset: u32) -> Result<u32, Refused> {
        let state = &self.state;
        Ok(match offset {
            DEVCMDSTAT => state.devcmdstat | if state.vbus { VBUS_DEBOUNCED } else { 0 },
            INFO => state.kind.revision | (state.error as u32) << ERR_CODE_AT | state.frame,
            EPLISTSTART => state.list,
            DATABUFSTART => state.buffers,
            LPM => 0,
            EPSKIP => state.skip,
            EPINUSE => state.in_use,
            EPBUFCFG => state.double,
            // "When this register is read, the same value as the USB interrupt
            // status register is returned."
            INTSTAT | INTSETSTAT => state.interrupts,
            INTEN => state.enabled,
            EPTOGGLE => state.toggles,
            _ => return Err(Refused::NoModel),
        })
    }

    fn register_write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let state = &mut self.state;
        match offset {
            DEVCMDSTAT => return self.command_write(value, cx),
            EPLISTSTART if state.kind.is_high_speed && value >> 20 != USB_RAM >> 20 => {
                return Err(Refused::Unmodelled("an endpoint list of USB1 outside the USB RAM"));
            }
            // The start addresses have their low bits "hard coded to 0".
            EPLISTSTART => state.list = value & !0xFF,
            DATABUFSTART if state.kind.is_high_speed && value & BUFFERS_PAGE != USB_RAM_REGION => {
                let what = "a DATABUFSTART of USB1 outside the 4 MB with the USB RAM";
                return Err(Refused::Unmodelled(what));
            }
            DATABUFSTART => state.buffers = value & BUFFERS_PAGE,
            LPM if value == 0 => {}
            LPM => return Err(Refused::Unmodelled("USB link power management")),
            // TinyUSB's driver sets all of its bits.
            EPSKIP => state.skip |= value & SKIP,
            EPINUSE => state.in_use = value & state.kind.double(),
            EPBUFCFG => state.double = value & state.kind.double(),
            INTSTAT => state.interrupts &= !value,
            INTEN | INTSETSTAT if value & !(state.kind.physical() | FRAME_INT | DEV_INT) != 0 => {
                return Err(Refused::Unmodelled(RESERVED));
            }
            INTEN => state.enabled = value,
            INTSETSTAT => state.interrupts |= value,
            INFO | EPTOGGLE => {
                return Err(Refused::Unmodelled("a write of a register that only reads"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}

impl Block for Usb {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.vbus_follow(cx);
        self.register_read(offset)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.vbus_follow(cx);
        self.register_write(offset, value, cx)
    }

    /// The chip lets go of the pins.
    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        self.state = State::new(self.state.kind);
    }

    fn sleep(&mut self, _: LowPower, _: &mut BusCx) -> Result<(), Refused> {
        if self.state.is_attached() {
            return Err(Refused::Unmodelled(
                "a low-power mode while the device is connected (DCON)",
            ));
        }
        Ok(())
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        self.state = State::new(self.state.kind);
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.state.interrupts & self.state.enabled != 0) << self.irq
    }
}

/// Report each stop of the clock while the device is attached and not
/// suspended.
async fn clock_watch(cx: Cx<Bus<Usb>>) {
    let mut ran = true;
    loop {
        cx.clock_changed().await;
        cx.access(|bus, cx| {
            let (now, state) = (cx.time(), &bus.block.state);
            let is_at_work = state.is_attached() && state.devcmdstat & DSUS == 0;
            let clocks = &cx.shared::<Shared>().clocks;
            let runs = clocks.usb_deviation(state.kind.function, now).is_some();
            if std::mem::replace(&mut ran, runs) && !runs && is_at_work {
                cx.report(Finding::clock_stopped(now, state.kind.name));
            }
        });
    }
}
