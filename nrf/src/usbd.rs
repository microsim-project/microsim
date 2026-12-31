//! USBD, the full-speed USB device.
//!
//! 4413_417 v1.11 section 6.35. Firmware enables it, waits for READY in
//! EVENTCAUSE and for USBPWRRDY of POWER, and connects the pull-up. From the
//! first USB reset on, the USBD answers what the host sends to its address.
//!
//! The packets are the bus's part, in [`bus`]. EasyDMA moves the data between
//! the RAM and a buffer of 64 bytes for each endpoint and direction, whose
//! state says how the next token is answered.
//!
//! # Control transfers
//!
//! The data of a SETUP goes to the registers from BMREQUESTTYPE to WLENGTHH.
//! After it endpoint 0 answers NAK until firmware goes on:
//!
//! - STARTEPIN0 fetches the data for the next IN.
//! - EP0RCVOUT takes the next OUT, whose data STARTEPOUT0 stores.
//! - EP0STATUS lets the status stage complete.
//! - EP0STALL answers STALL until the next SETUP.
//!
//! "The USBD peripheral handles the SetAddress transfer by itself": its status
//! stage needs no task, and USBADDR changes after it (section 6.35.9).
//! EP0SETUP comes for it too, as firmware is to follow the state of the device.
//!
//! A status stage is an OUT after a control read, and otherwise an IN. Figure
//! 205 has an OUT for a control read without data too, where USB 2.0 figure
//! 8-37 has an IN. EP0STATUS lets either complete then.
//!
//! # Bulk and interrupt transfers
//!
//! Endpoints 1 to 7 answer while EPINEN or EPOUTEN has them enabled. An IN gets
//! the data that EasyDMA fetched last, once, and an OUT is taken once a write
//! to SIZE.EPOUT[n] or the end of a transfer from the buffer has opened it.
//! EPDATA and EPDATASTATUS tell of both. A halted endpoint answers STALL, by
//! EPSTALL.
//!
//! The document does not say that a USB reset has the data toggles start with
//! DATA0 and empties the buffers. Here it does both.
// TODO: check that on hardware.
//!
//! Fetching data for an IN before the host has taken the last is a fault, as
//! the document does not have it, and so is a buffer that is not aligned to 32
//! bits (section 6.35.10).
//!
//! # Isochronous transfers
//!
//! Endpoint 8 has two buffers for each direction, which each SOF swaps: the bus
//! has one while EasyDMA has the other. So an IN gets the data that was fetched
//! in the frame before, or what ISOINCONFIG says if there is none, and
//! SIZE.ISOOUT and STARTISOOUT are for the packet of the frame before. Nothing
//! is acknowledged, and EPDATA does not come.
//!
//! FRAMECNTR counts the SOFs, as section 6.35.11 has it: "Every start of frame
//! increments a free-running counter". TinyUSB's driver takes it for the frame
//! number that the SOF brings, which has as many bits.
// TODO: check on hardware which it is.
//!
//! # Suspend and resume
//!
//! SUSPEND of EVENTCAUSE tells of a bus that is idle for 3 ms, and RESUME of
//! the host's signalling that ends it. LOWPOWER only does something while the
//! bus is suspended: the tasks and the registers of section 6.35.12 are a fault
//! then. The current is not modelled.
//!
//! To wake the host, firmware leaves the low power mode, waits for
//! USBWUALLOWED, and has DPDMDRIVE drive K: until DPDMNODRIVE, or by "Resume"
//! of DPDMVALUE from 5 ms after the bus went idle, for 5 ms. The document has
//! 50 µs too, "depending on bus state", without saying for which. On a bus that
//! is not suspended DPDMDRIVE is a fault. The host's signalling after it gives
//! no RESUME, as the device has ended the suspend. TinyUSB's driver says the
//! same: "There is no Resume interrupt for remote wakeup".
// TODO: check on hardware when Resume lasts 50 µs, and that a remote wake-up
// gives no RESUME.
//!
//! # Clocks and timing
//!
//! The USBD counts the 48 MHz of its PLL, which here always runs. The HFXO has
//! to run while the device is to answer: "The USBD will not be able to respond
//! to USB traffic unless HFXO is enabled and stable" (section 6.35.7.1). A
//! token to the device without it is a fault.
//!
//! READY comes [`READY_AFTER`] the write to ENABLE, and USBWUALLOWED as long
//! after the one of ForceNormal to LOWPOWER. EasyDMA takes no time, as
//! with the other peripherals. Disabling the USBD takes none either, and
//! returns the registers that only an enabled USBD has to their reset values.
//!
//! A read of ISOSPLIT is the exception, as nrfx's driver makes one in an
//! assertion before it enables the USBD. It reads as after reset then.
// TODO: check on hardware what ISOSPLIT reads as then.
// TODO: measure on hardware how long enabling, disabling and EasyDMA take, and
// which registers keep their values while the USBD is disabled.
//!
//! # Errata
//!
//! By 4413_679 v1.4 section 3.22, erratum 187, the USBD never gets ready after
//! a soft reset without a workaround. Here that is a fault. The document says
//! the same of a new firmware in the flash, which the model does not know of.
//!
//! By section 3.30, erratum 199, the USBD does no tasks during EasyDMA without
//! a workaround. As EasyDMA takes no time, that never happens here. The writes
//! of the workaround have no effect.
//!
//! By section 3.12, erratum 166, the buffers of the isochronous endpoints
//! overlap without a workaround. A transfer without it is a fault.
//!
//! # Registers that are not documented
//!
//! The workaround for erratum 166 writes an address to 0x800 and a value to
//! 0x804. nrfx's driver, `usbd_ep_abort` of `nrfx_usbd.c` in v4.7.1, uses them
//! too, to abort an IN: "Workaround: Disarm the endpoint if there is any data
//! buffered." That and its code are the only source. Here the write empties
//! the buffer, so that the endpoint answers NAK, and leaves the data toggle.
//! At other addresses, and with other values, they are a fault.
// TODO: check on hardware what disarming an endpoint does.
//!
//! # What has no model, and faults
//!
//! ISOOUTCRC, for an isochronous packet with an error, and driving J by
//! DPDMDRIVE.

mod bus;

use std::array;
use std::pin::Pin;

use microsim_core::peripheral::{BusCx, Reset, Signal, Size, task};
use microsim_core::sim::net::{DriverId, Electrical, NetId};
use microsim_core::sim::{self, Time, first};
use microsim_proto::usb::packet::DataPid;
use microsim_proto::usb::{Connection, Pins};

use crate::Shared;
use crate::easydma::Channel;
use crate::interface::{self, Block, Io, Model, Refused, Short, WAKE};
use crate::nvmc::Area;

type Cx = task::Cx<Block<Usbd>>;

/// The clock of the USBD in Hz, fUSB,CLK (section 6.35.14.1).
pub(crate) const HZ: u64 = 48_000_000;

/// From ENABLE to READY: "Waiting for peripheral to enable, this should take a
/// few µs" (4413_679 v1.4 section 3.22).
const READY_AFTER: Time = Time::from_us(3);

/// TWTRSM, how long the bus is idle before a device may wake the host (USB 2.0
/// section 7.1.7.7). "Using the recommended resume value in DPDMVALUE [...]
/// takes care of this" (section 6.35.7.3).
const IDLE_BEFORE_WAKE: Time = Time::from_ms(5);

/// How long Resume of DPDMVALUE drives K on a suspended bus (section
/// 6.35.13.92).
const DRIVE_K: Time = Time::from_ms(5);

/// RUSB,PU,IDLE, the pull-up on D+ in ohms, typical (section 6.35.14.1). The
/// one for an active bus, of 2300 ohms, has no model.
const PULL_UP: Electrical = Electrical { pull_up: 1200.0, ..Electrical::PLACEHOLDER };

/// The size of the buffer of an endpoint that is not isochronous.
const BUFFER: u32 = 64;

/// The most that a packet of the isochronous endpoint has, with the buffer for
/// one direction and split between both (section 6.35.11).
const ISO_BUFFER: u32 = 1023;
const ISO_BUFFER_HALF: u32 = 512;

const STARTEPIN0: u32 = 0x004;
const STARTEPOUT0: u32 = 0x028;
const EP0RCVOUT: u32 = 0x04C;
const EP0STATUS: u32 = 0x050;
const EP0STALL: u32 = 0x054;
const DPDMDRIVE: u32 = 0x058;
const DPDMNODRIVE: u32 = 0x05C;

const USBRESET: u32 = 0x100;
const STARTED: u32 = 0x104;
const ENDEPIN0: u32 = 0x108;
const EP0DATADONE: u32 = 0x128;
const ENDISOIN: u32 = 0x12C;
const ENDEPOUT0: u32 = 0x130;
const SOF: u32 = 0x154;
const USBEVENT: u32 = 0x158;
const EP0SETUP: u32 = 0x15C;
const EPDATA: u32 = 0x160;

const EVENTCAUSE: u32 = 0x400;
const HALTED_IN: u32 = 0x420;
const HALTED_OUT: u32 = 0x444;
const EPSTATUS: u32 = 0x468;
const EPDATASTATUS: u32 = 0x46C;
const USBADDR: u32 = 0x470;
const BMREQUESTTYPE: u32 = 0x480;
const WLENGTHH: u32 = 0x49C;
const SIZE_EPOUT0: u32 = 0x4A0;
const SIZE_EPOUT7: u32 = 0x4BC;
const SIZE_ISOOUT: u32 = 0x4C0;
const ENABLE: u32 = 0x500;
const USBPULLUP: u32 = 0x504;
const DPDMVALUE: u32 = 0x508;
const DTOGGLE: u32 = 0x50C;
const EPINEN: u32 = 0x510;
const EPOUTEN: u32 = 0x514;
const EPSTALL: u32 = 0x518;
const ISOSPLIT: u32 = 0x51C;
const FRAMECNTR: u32 = 0x520;
const LOWPOWER: u32 = 0x52C;
const ISOINCONFIG: u32 = 0x530;
const EPIN0: u32 = 0x600;
const EPOUT0: u32 = 0x700;
const CHANNELS_END: u32 = 0x800;
/// How far the registers of the channels are apart.
const CHANNEL: u32 = 0x14;
/// The undocumented registers for the address of a setting inside the USBD, and
/// for its value.
const INNER_ADDRESS: u32 = 0x800;
const INNER_VALUE: u32 = 0x804;
/// What the workaround for erratum 166 writes to them.
const ISO_BUFFERS: (u32, u32) = (0x7E3, 0x40);
/// What disarms the IN endpoint 0, and 1. The addresses of the others follow at
/// steps of 2.
const DISARM_IN0: (u32, u32) = (0x7B4, 1 << 2);
const DISARM_IN1: (u32, u32) = (0x7B6, 1 << 1);
/// The register of the workaround for erratum 199, and what it writes there.
const TASKS_IN_DMA: u32 = 0xC1C;
const TASKS_IN_DMA_ON: u32 = 0x82;

/// The registers that section 6.35.12 says cannot be accessed while the USBD is
/// not enabled and ready, besides the tasks: from HALTED.EPIN[0] to
/// HALTED.EPOUT[7], from USBADDR to SIZE.ISOOUT, USBPULLUP, and from DTOGGLE to
/// FRAMECNTR.
fn is_limited(offset: u32) -> bool {
    matches!(offset, 0x420..=0x460 | 0x470..=0x4C0 | USBPULLUP | 0x50C..=0x520)
}

/// The IN endpoint that the setting at `inner` disarms, and the bit that does,
/// if it is one of those.
fn disarmed(inner: u32) -> Option<(usize, u32)> {
    if inner == DISARM_IN0.0 {
        return Some((0, DISARM_IN0.1));
    }
    let after = inner.checked_sub(DISARM_IN1.0)?;
    let number = after as usize / 2 + 1;
    (after.is_multiple_of(2) && number < ISO).then_some((number, DISARM_IN1.1))
}

/// The bits of EVENTCAUSE.
const SUSPEND: u32 = 1 << 8;
const RESUME: u32 = 1 << 9;
const USBWUALLOWED: u32 = 1 << 10;
const READY: u32 = 1 << 11;

/// The states of DPDMVALUE.
const DPDM_RESUME: u32 = 1;
const DPDM_J: u32 = 2;
const DPDM_K: u32 = 4;

/// IO of DTOGGLE and EPSTALL, for an IN endpoint, and STALL of EPSTALL.
const IO: u32 = 1 << 7;
const STALL: u32 = 1 << 8;
/// Where VALUE is in DTOGGLE.
const VALUE: u32 = 8;
/// HalfIN of ISOSPLIT.
const HALF_IN: u32 = 0x80;
/// ZERO of SIZE.ISOOUT.
const ZERO: u32 = 1 << 16;
/// The bits of FRAMECNTR.
const FRAMES: u32 = 0x7FF;

/// How many endpoints there are for each direction, with the isochronous one,
/// which is the last.
const ENDPOINTS: usize = 9;
const ISO: usize = 8;

/// What D+ and D- are on.
#[derive(Clone, Copy)]
pub(crate) struct Wires {
    pins: Pins,
    connection: Connection,
    pull_up: DriverId,
}

impl Wires {
    pub fn new(sim: &mut sim::Builder, dp: NetId, dm: NetId) -> Wires {
        let pins = Pins { dp, dm };
        let connection = Connection::new(sim, pins, "the nRF52840's USBD");
        Wires { pins, connection, pull_up: sim.driver_add(dp, PULL_UP) }
    }
}

/// Where the USBD stands between disabled and enabled.
#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Disabled,
    /// It is ready at this cycle.
    Enabling(u64),
    Ready,
}

/// The low power mode, by LOWPOWER.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Power {
    Normal,
    Low,
    /// It is back to normal at this cycle.
    Waking(u64),
}

/// The K that DPDMDRIVE has the device drive.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Wake {
    /// When and for how long the hardware has it.
    Resume,
    /// Until DPDMNODRIVE.
    K,
}

/// What endpoint 0 does since the last SETUP.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stage {
    /// The data stage, or none yet.
    Data,
    /// Firmware lets the status stage complete.
    Status,
    /// The request is a SET_ADDRESS with this address.
    Address(u8),
    Stalled,
}

/// An endpoint for one direction: its channel, its buffer and its data toggle.
#[derive(Clone)]
struct Endpoint {
    channel: Channel,
    /// The data that is in the buffer, for the host or for the RAM.
    data: Option<Vec<u8>>,
    /// The other buffer of the isochronous endpoint, which the next SOF swaps
    /// in.
    next: Option<Vec<u8>>,
    /// The next OUT may write the buffer.
    is_open: bool,
    /// SIZE.EPOUT[n].
    size: u32,
    toggle: DataPid,
    is_enabled: bool,
    is_halted: bool,
}

impl Endpoint {
    /// The endpoint `number` after reset, when only endpoint 0 is enabled.
    fn new(number: usize) -> Endpoint {
        Endpoint {
            channel: Channel::default(),
            data: None,
            next: None,
            is_open: false,
            // SIZE.ISOOUT is the one register that resets to another value.
            size: if number == ISO { ZERO } else { 0 },
            toggle: DataPid::Data0,
            is_enabled: number == 0,
            is_halted: false,
        }
    }

    /// Forget the buffer, and go on with `toggle`.
    fn restart(&mut self, toggle: DataPid) {
        (self.data, self.next, self.is_open, self.toggle) = (None, None, false, toggle);
    }
}

/// One of the endpoints with an address, and so with a direction.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Address {
    number: usize,
    is_in: bool,
}

impl Address {
    /// The one that a value of DTOGGLE or EPSTALL names.
    fn of(value: u32) -> Address {
        Address { number: (value & 7) as usize, is_in: value & IO != 0 }
    }

    /// Its bit in EPSTATUS and EPDATASTATUS.
    fn bit(self) -> u32 {
        1 << (self.number + if self.is_in { 0 } else { 16 })
    }
}

/// A transfer by EasyDMA.
#[derive(Clone, Copy)]
struct Transfer {
    endpoint: Address,
    address: u32,
    size: u32,
}

/// How the device answers a token.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Answer {
    Nothing,
    Nak,
    Stall,
    /// Send this, or take what the host sends with this PID.
    Data(DataPid, Vec<u8>),
}

#[derive(Clone)]
pub(crate) struct Usbd {
    ram: Area,
    /// The address of POWER, which has the regulator.
    power: u32,
    wires: Wires,
    /// Erratum 187: the USBD does not get ready without the workaround.
    needs_workaround: bool,
    state: State,
    lowpower: Power,
    /// While the bus is suspended, when it has been idle for
    /// [`IDLE_BEFORE_WAKE`].
    suspended: Option<Time>,
    wake: Option<Wake>,
    dpdmvalue: u32,
    is_pulled_up: bool,
    /// The host has reset the device since it was attached.
    is_reset: bool,
    cause: u32,
    epstatus: u32,
    epdatastatus: u32,
    /// The endpoint that DTOGGLE selects.
    selected: Address,
    isosplit: u32,
    isoinconfig: u32,
    /// What was written to [`INNER_ADDRESS`].
    inner: u32,
    /// The workaround for erratum 166 was made.
    iso_buffers: bool,
    frame: u32,
    address: u8,
    request: [u8; 8],
    stage: Stage,
    r#in: [Endpoint; ENDPOINTS],
    out: [Endpoint; ENDPOINTS],
    transfer: Option<Transfer>,
}

impl Usbd {
    /// The USBD of a chip whose POWER is at `power`.
    pub fn new(ram: Area, power: u32, wires: Wires) -> Usbd {
        Usbd {
            ram,
            power,
            wires,
            needs_workaround: false,
            state: State::Disabled,
            lowpower: Power::Normal,
            suspended: None,
            wake: None,
            dpdmvalue: 0,
            is_pulled_up: false,
            is_reset: false,
            cause: 0,
            epstatus: 0,
            epdatastatus: 0,
            selected: Address::of(0),
            isosplit: 0,
            isoinconfig: 0,
            inner: 0,
            iso_buffers: false,
            frame: 0,
            address: 0,
            request: [0; 8],
            stage: Stage::Data,
            r#in: array::from_fn(Endpoint::new),
            out: array::from_fn(Endpoint::new),
            transfer: None,
        }
    }

    /// Whether the device pulls D+ up, which it needs its supply for.
    fn is_attached(&self, bus: &BusCx) -> bool {
        self.is_pulled_up && bus.shared::<Shared>().usb.is_powered
    }

    /// Generate USBEVENT, because of `cause`.
    fn event(&mut self, cause: u32, io: &mut Io) {
        self.cause |= cause;
        io.event(USBEVENT);
    }

    /// Write ENABLE.
    fn enable(&mut self, is_enabled: bool, io: &mut Io) -> Result<(), Refused> {
        if is_enabled == (self.state != State::Disabled) {
            return Ok(());
        }
        if is_enabled && self.needs_workaround && !io.bus.shared::<Shared>().usb.can_enable {
            return Err(Refused::Undefined(
                "enabling the USBD after a soft reset without the workaround for erratum 187, \
                 with which it does not get ready",
            ));
        }
        if is_enabled {
            let ready = io.bus.clock.edge_at_or_after(io.bus.time() + READY_AFTER);
            self.state = State::Enabling(ready);
        } else {
            *self = Usbd {
                needs_workaround: self.needs_workaround,
                cause: self.cause,
                epstatus: self.epstatus,
                epdatastatus: self.epdatastatus,
                ..Usbd::new(self.ram, self.power, self.wires)
            };
        }
        io.bus.shared_mut::<Shared>().usb.is_enabled = is_enabled;
        io.bus.peripheral_signal(self.power, Signal { number: WAKE, data: [self.power, 0] });
        Ok(())
    }

    /// The device left the bus.
    fn detach(&mut self) {
        self.is_reset = false;
        (self.suspended, self.wake) = (None, None);
        self.bus_reset();
    }

    /// A USB reset. "all data endpoints are disabled and the USBADDR reset to
    /// 0" (section 6.35.6).
    fn bus_reset(&mut self) {
        (self.address, self.stage) = (0, Stage::Data);
        for (number, endpoint) in self.r#in.iter_mut().chain(&mut self.out).enumerate() {
            endpoint.restart(DataPid::Data0);
            endpoint.is_enabled = number % ENDPOINTS == 0;
            endpoint.is_halted = false;
        }
    }

    fn endpoint(&mut self, Address { number, is_in }: Address) -> &mut Endpoint {
        if is_in { &mut self.r#in[number] } else { &mut self.out[number] }
    }

    /// A SETUP with `request`, after which the data and the status stage start
    /// with DATA1 (USB 2.0 section 8.5.3).
    fn setup(&mut self, request: [u8; 8], io: &mut Io) {
        self.request = request;
        // SET_ADDRESS to the device (USB 2.0 section 9.4.6).
        let is_address = request[..2] == [0x00, 0x05];
        self.stage = if is_address { Stage::Address(request[2] & 0x7F) } else { Stage::Data };
        for endpoint in [&mut self.r#in[0], &mut self.out[0]] {
            endpoint.restart(DataPid::Data1);
            // "receiving a SETUP will override its state" (section 6.35.10).
            endpoint.is_halted = false;
        }
        io.event(EP0SETUP);
    }

    /// Whether the request has a status stage that is an OUT.
    fn is_status_out(&self) -> bool {
        self.request[0] & 0x80 != 0
    }

    /// Whether the request has a status stage that is an IN.
    fn is_status_in(&self) -> bool {
        !self.is_status_out() || self.request[6..] == [0, 0]
    }

    /// The answer to a token to `address` for an IN or an OUT.
    fn answer(&self, address: Address) -> Answer {
        let Address { number, is_in } = address;
        let endpoint = if is_in { &self.r#in[number] } else { &self.out[number] };
        match &endpoint.data {
            _ if !endpoint.is_enabled => Answer::Nothing,
            _ if endpoint.is_halted => Answer::Stall,
            _ if number == 0 => self.control_answer(is_in),
            None if number == ISO && is_in && self.isoinconfig == 0 => Answer::Nothing,
            None if number == ISO && is_in => Answer::Data(DataPid::Data0, Vec::new()),
            Some(data) if is_in => Answer::Data(endpoint.toggle, data.clone()),
            _ if endpoint.is_open => Answer::Data(endpoint.toggle, Vec::new()),
            _ => Answer::Nak,
        }
    }

    /// The answer of endpoint 0.
    fn control_answer(&self, is_in: bool) -> Answer {
        let status = Answer::Data(DataPid::Data1, Vec::new());
        match self.stage {
            Stage::Stalled => Answer::Stall,
            Stage::Address(_) if is_in => status,
            Stage::Status if is_in && self.is_status_in() => status,
            Stage::Status if !is_in && self.is_status_out() => status,
            Stage::Data if is_in => match &self.r#in[0].data {
                Some(data) => Answer::Data(self.r#in[0].toggle, data.clone()),
                None => Answer::Nak,
            },
            Stage::Data if self.out[0].is_open => Answer::Data(self.out[0].toggle, Vec::new()),
            _ => Answer::Nak,
        }
    }

    /// The host has acknowledged the data of the IN endpoint `number`.
    fn sent(&mut self, number: usize, io: &mut Io) {
        match self.stage {
            Stage::Address(address) if number == 0 => {
                (self.address, self.stage) = (address, Stage::Data);
                return;
            }
            Stage::Status if number == 0 => return,
            _ => {}
        }
        self.r#in[number].data = None;
        self.data_done(Address { number, is_in: true }, io);
    }

    /// `address` and the host have completed a transaction with data.
    fn data_done(&mut self, address: Address, io: &mut Io) {
        let endpoint = self.endpoint(address);
        endpoint.toggle = endpoint.toggle.other();
        if address.number == 0 {
            io.event(EP0DATADONE);
        } else {
            self.epdatastatus |= address.bit();
            io.event(EPDATA);
        }
    }

    /// The device has acknowledged `data` for the OUT endpoint `number`.
    fn received(&mut self, number: usize, data: Vec<u8>, io: &mut Io) -> Result<(), Refused> {
        if number == 0 && self.stage != Stage::Data {
            return match data[..] {
                [] => Ok(()),
                _ => Err(Refused::Undefined("a status stage of the USBD's endpoint 0 with data")),
            };
        }
        if data.len() > BUFFER as usize {
            return Err(Refused::Undefined("an OUT to the USBD of more than 64 bytes"));
        }
        let endpoint = &mut self.out[number];
        endpoint.size = data.len() as u32;
        (endpoint.data, endpoint.is_open) = (Some(data), false);
        self.data_done(Address { number, is_in: false }, io);
        Ok(())
    }

    /// A start of frame.
    fn frame_start(&mut self, io: &mut Io) {
        self.frame = (self.frame + 1) & FRAMES;
        for endpoint in [&mut self.r#in[ISO], &mut self.out[ISO]] {
            endpoint.data = endpoint.next.take();
        }
        self.out[ISO].size = match &self.out[ISO].data {
            None => 0,
            Some(data) if data.is_empty() => ZERO,
            Some(data) => data.len() as u32,
        };
        io.event(SOF);
    }

    /// `data` has come for the isochronous endpoint.
    fn iso_received(&mut self, data: Vec<u8>) -> Result<(), Refused> {
        self.iso_check(data.len() as u32)?;
        self.out[ISO].next = Some(data);
        Ok(())
    }

    /// Whether the buffer of the isochronous endpoint has room for a packet of
    /// `size`.
    fn iso_check(&self, size: u32) -> Result<(), Refused> {
        if !self.iso_buffers {
            return Err(Refused::Undefined(
                "an isochronous transfer of the USBD without the workaround for erratum 166, \
                 without which the buffers overlap",
            ));
        }
        let is_split = self.isosplit == HALF_IN;
        if !is_split && self.r#in[ISO].is_enabled && self.out[ISO].is_enabled {
            return Err(Refused::Undefined(
                "an isochronous transfer of the USBD with both endpoints enabled, while ISOSPLIT \
                 has the buffer for one",
            ));
        }
        if size > if is_split { ISO_BUFFER_HALF } else { ISO_BUFFER } {
            return Err(Refused::Undefined(
                "an isochronous packet of the USBD that does not fit its buffer",
            ));
        }
        Ok(())
    }

    /// Start a transfer by EasyDMA for the endpoint `address`.
    fn transfer_start(&mut self, address: Address, io: &mut Io) -> Result<(), Refused> {
        if self.transfer.is_some() {
            return Err(Refused::Undefined("a transfer by the USBD's EasyDMA during another"));
        }
        let ram = self.ram;
        let endpoint = self.endpoint(address);
        let buffer = endpoint.channel.buffer(ram)?;
        if address.number != 0 && !buffer.address.is_multiple_of(4) {
            return Err(Refused::Undefined(
                "a buffer for a bulk or interrupt endpoint of the USBD that is not aligned to 32 \
                 bits",
            ));
        }
        let is_iso = address.number == ISO;
        let data = if is_iso && address.is_in { &endpoint.next } else { &endpoint.data };
        let size = match data {
            Some(_) if address.is_in && address.number != 0 => {
                return Err(Refused::Undefined(
                    "a transfer to an endpoint of the USBD before the host has taken the last data",
                ));
            }
            _ if address.is_in => buffer.size,
            Some(data) => buffer.size.min(data.len() as u32),
            // Figure 211 has MAXCNT set to SIZE.ISOOUT.
            None if is_iso && buffer.size == 0 => 0,
            None => {
                return Err(Refused::Undefined(
                    "a transfer from an endpoint of the USBD that has received nothing",
                ));
            }
        };
        if is_iso {
            self.iso_check(size)?;
        }
        self.transfer = Some(Transfer { endpoint: address, address: buffer.address, size });
        self.epstatus |= address.bit();
        io.event(STARTED);
        Ok(())
    }

    /// The transfer is over. `data` is what it read from the RAM.
    fn transfer_end(&mut self, transfer: Transfer, data: Vec<u8>, io: &mut Io) {
        self.transfer = None;
        let address = transfer.endpoint;
        let endpoint = self.endpoint(address);
        endpoint.channel.amount = transfer.size;
        if address.number == ISO && address.is_in {
            endpoint.next = Some(data);
        } else {
            endpoint.data = address.is_in.then_some(data);
        }
        // Section 6.35.10.2: the endpoint accepts the next OUT then. Endpoint 0
        // needs EP0RCVOUT.
        endpoint.is_open = !address.is_in && address.number != 0;
        io.event(match (address.number, address.is_in) {
            (ISO, true) => ENDISOIN,
            (number, true) => ENDEPIN0 + 4 * number as u32,
            // The one of the isochronous endpoint follows the others.
            (number, false) => ENDEPOUT0 + 4 * number as u32,
        });
    }

    /// The channel with the register at `offset`, and the register's offset in
    /// it.
    fn channel(&mut self, offset: u32) -> Result<(&mut Channel, u32), Refused> {
        let is_in = offset < EPOUT0;
        let offset = offset - if is_in { EPIN0 } else { EPOUT0 };
        let number = (offset / CHANNEL) as usize;
        if number >= ENDPOINTS {
            return Err(Refused::NoModel);
        }
        Ok((&mut self.endpoint(Address { number, is_in }).channel, offset % CHANNEL))
    }

    /// The bits of EPINEN or EPOUTEN.
    fn enabled(endpoints: &[Endpoint]) -> u32 {
        let bits = endpoints.iter().enumerate();
        bits.fold(0, |bits, (n, endpoint)| bits | u32::from(endpoint.is_enabled) << n)
    }

    /// Write EPINEN or EPOUTEN.
    fn enabled_set(endpoints: &mut [Endpoint], value: u32) -> Result<(), Refused> {
        if value >> ENDPOINTS != 0 {
            return Err(Refused::Undefined("a write of 1 to a reserved bit of EPINEN or EPOUTEN"));
        }
        for (n, endpoint) in endpoints.iter_mut().enumerate() {
            endpoint.is_enabled = value >> n & 1 != 0;
        }
        Ok(())
    }

    /// Write DTOGGLE: "First write this register with VALUE=Nop to select the
    /// endpoint, then either read it to get the status from VALUE, or write it
    /// again with VALUE=Data0 or Data1" (section 6.35.13.93).
    fn toggle_set(&mut self, value: u32) -> Result<(), Refused> {
        let address = Address::of(value);
        let toggle = match value >> VALUE {
            0 => {
                self.selected = address;
                return Ok(());
            }
            1 => DataPid::Data0,
            2 => DataPid::Data1,
            _ => return Err(Refused::Undefined("a reserved VALUE of DTOGGLE")),
        };
        // TinyUSB writes DATA0 without selecting the endpoint as it opens one.
        // What that does is open, but for a toggle that is DATA0 already.
        if address != self.selected && self.endpoint(address).toggle != toggle {
            return Err(Refused::Undefined(
                "a data toggle changed by DTOGGLE without selecting its endpoint first",
            ));
        }
        self.endpoint(address).toggle = toggle;
        Ok(())
    }

    /// Read DTOGGLE.
    fn toggle(&mut self) -> u32 {
        let address = self.selected;
        let value = if self.endpoint(address).toggle == DataPid::Data0 { 1 } else { 2 };
        address.number as u32 | if address.is_in { IO } else { 0 } | value << VALUE
    }

    /// Write the setting that [`INNER_ADDRESS`] has the address of.
    fn inner_set(&mut self, value: u32) -> Result<(), Refused> {
        if (self.inner, value) == ISO_BUFFERS {
            self.iso_buffers = true;
            return Ok(());
        }
        match disarmed(self.inner) {
            Some((number, bit)) if value == bit => {
                let is_it =
                    |transfer: &Transfer| transfer.endpoint == Address { number, is_in: true };
                if self.transfer.as_ref().is_some_and(is_it) {
                    return Err(Refused::Undefined(
                        "disarming an endpoint of the USBD while EasyDMA fetches its data",
                    ));
                }
                self.r#in[number].data = None;
                Ok(())
            }
            _ => Err(Refused::NoModel),
        }
    }

    /// Write LOWPOWER.
    fn lowpower_set(&mut self, is_low: bool, io: &mut Io) -> Result<(), Refused> {
        if self.state != State::Ready {
            return Err(Refused::Undefined("a write to LOWPOWER before the USBD is ready"));
        }
        // TinyUSB's `tud_remote_wakeup` writes ForceNormal again if it is
        // called while the host resumes. A write that changes nothing does
        // nothing here. TODO: check on hardware that it does not give
        // USBWUALLOWED again.
        match self.lowpower {
            _ if is_low => self.lowpower = Power::Low,
            Power::Low => {
                let awake = io.bus.clock.edge_at_or_after(io.bus.time() + READY_AFTER);
                self.lowpower = Power::Waking(awake);
            }
            Power::Waking(_) | Power::Normal => {}
        }
        Ok(())
    }

    /// Do DPDMDRIVE.
    fn wake_start(&mut self, io: &Io) -> Result<(), Refused> {
        if self.suspended.is_none() {
            return Err(Refused::Undefined(
                "driving D+ and D- by DPDMDRIVE while the bus is not suspended",
            ));
        }
        // "To do so, the HFXO needs to be enabled first."
        if !io.bus.shared::<Shared>().hfxo {
            return Err(Refused::Undefined(
                "a remote wake-up by the USBD while the HFXO does not run",
            ));
        }
        self.wake = Some(match self.dpdmvalue {
            DPDM_RESUME => Wake::Resume,
            DPDM_K => Wake::K,
            DPDM_J => return Err(Refused::Unmodelled("driving J on the bus by DPDMDRIVE")),
            _ => return Err(Refused::Undefined("DPDMDRIVE without a state in DPDMVALUE")),
        });
        Ok(())
    }

    /// "Some of the registers in USBD cannot be accessed" (section 6.35.12).
    fn check(&self) -> Result<(), Refused> {
        if self.suspended.is_some() && self.lowpower != Power::Normal {
            return Err(Refused::Undefined(
                "a task or a register of the USBD that it does not have in low power mode while \
                 the bus is suspended",
            ));
        }
        if self.state == State::Ready {
            return Ok(());
        }
        Err(Refused::Undefined(
            "a task or a register of the USBD that it does not have before it is enabled and \
             ready",
        ))
    }
}

impl Model for Usbd {
    const SHORTS: &'static [Short] = &[
        (0, EP0DATADONE, STARTEPIN0),
        (1, EP0DATADONE, STARTEPOUT0),
        (2, EP0DATADONE, EP0STATUS),
        (3, ENDEPOUT0, EP0STATUS),
        (4, ENDEPOUT0, EP0RCVOUT),
    ];

    /// nrfx's driver reads each task back after it wrote it, for the write to
    /// be done, and does not look at the value.
    const READS_TASKS: bool = true;

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        self.check()?;
        match task {
            STARTEPIN0..STARTEPOUT0 => {
                let number = (task - STARTEPIN0) as usize / 4;
                return self.transfer_start(Address { number, is_in: true }, io);
            }
            STARTEPOUT0..EP0RCVOUT => {
                let number = (task - STARTEPOUT0) as usize / 4;
                return self.transfer_start(Address { number, is_in: false }, io);
            }
            EP0STATUS | EP0STALL if matches!(self.stage, Stage::Address(_)) => {
                return Err(Refused::Undefined(
                    "a status stage or a stall by firmware for a SET_ADDRESS, which the USBD \
                     handles by itself",
                ));
            }
            EP0RCVOUT => self.out[0].is_open = true,
            EP0STATUS => self.stage = Stage::Status,
            EP0STALL => self.stage = Stage::Stalled,
            DPDMDRIVE => return self.wake_start(io),
            DPDMNODRIVE => self.wake = None,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        self.transfer.is_some()
    }

    fn next(&self, _: &Io) -> Option<u64> {
        match (self.state, self.lowpower) {
            (State::Enabling(cycle), _) | (_, Power::Waking(cycle)) => Some(cycle),
            _ => None,
        }
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        if self.state == State::Ready {
            self.lowpower = Power::Normal;
            self.event(USBWUALLOWED, io);
        } else {
            self.state = State::Ready;
            self.event(READY, io);
        }
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        if is_limited(offset) && offset != ISOSPLIT {
            self.check()?;
        }
        Ok(match offset {
            EVENTCAUSE => self.cause,
            EPSTATUS => self.epstatus,
            EPDATASTATUS => self.epdatastatus,
            USBADDR => self.address.into(),
            BMREQUESTTYPE..=WLENGTHH => self.request[(offset - BMREQUESTTYPE) as usize / 4].into(),
            SIZE_EPOUT0..=SIZE_ISOOUT => self.out[(offset - SIZE_EPOUT0) as usize / 4].size,
            HALTED_IN..0x440 => self.r#in[(offset - HALTED_IN) as usize / 4].is_halted.into(),
            HALTED_OUT..0x464 => self.out[(offset - HALTED_OUT) as usize / 4].is_halted.into(),
            DTOGGLE => self.toggle(),
            EPINEN => Usbd::enabled(&self.r#in),
            EPOUTEN => Usbd::enabled(&self.out),
            EPSTALL => {
                return Err(Refused::Undefined("a read of EPSTALL, which is write-only"));
            }
            ISOSPLIT => self.isosplit,
            FRAMECNTR => self.frame,
            ISOINCONFIG => self.isoinconfig,
            DPDMVALUE => self.dpdmvalue,
            LOWPOWER => u32::from(self.lowpower == Power::Low),
            // nrfx's driver sets a bit in what it reads. What else is there is
            // not known.
            INNER_VALUE if disarmed(self.inner).is_some() => 0,
            ENABLE => u32::from(self.state != State::Disabled),
            USBPULLUP => self.is_pulled_up.into(),
            EPIN0..CHANNELS_END => {
                let (channel, register) = self.channel(offset)?;
                channel.read(register)?
            }
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        if is_limited(offset) {
            self.check()?;
        }
        match offset {
            // "Write '1' to clear."
            EVENTCAUSE => self.cause &= !value,
            EPSTATUS => self.epstatus &= !value,
            EPDATASTATUS => self.epdatastatus &= !value,
            ENABLE | USBPULLUP | LOWPOWER | ISOINCONFIG if value > 1 => {
                return Err(Refused::Undefined(
                    "a reserved value of ENABLE, USBPULLUP, LOWPOWER or ISOINCONFIG",
                ));
            }
            ENABLE => return self.enable(value == 1, io),
            USBPULLUP => self.is_pulled_up = value == 1,
            LOWPOWER => return self.lowpower_set(value == 1, io),
            DPDMVALUE if matches!(value, 0 | DPDM_RESUME | DPDM_J | DPDM_K) => {
                self.dpdmvalue = value;
            }
            DPDMVALUE => return Err(Refused::Undefined("a reserved value of DPDMVALUE")),
            // "Write to any value to accept further OUT traffic on this
            // endpoint, and overwrite the intermediate buffer".
            SIZE_EPOUT0..=SIZE_EPOUT7 => {
                let endpoint = &mut self.out[(offset - SIZE_EPOUT0) as usize / 4];
                (endpoint.data, endpoint.size, endpoint.is_open) = (None, 0, true);
            }
            DTOGGLE => return self.toggle_set(value),
            EPINEN => return Usbd::enabled_set(&mut self.r#in, value),
            EPOUTEN => return Usbd::enabled_set(&mut self.out, value),
            EPSTALL => self.endpoint(Address::of(value)).is_halted = value & STALL != 0,
            ISOINCONFIG => self.isoinconfig = value,
            ISOSPLIT if matches!(value, 0 | HALF_IN) => self.isosplit = value,
            ISOSPLIT => return Err(Refused::Undefined("a reserved value of ISOSPLIT")),
            TASKS_IN_DMA if matches!(value, 0 | TASKS_IN_DMA_ON) => {}
            INNER_ADDRESS if value == ISO_BUFFERS.0 || disarmed(value).is_some() => {
                self.inner = value;
            }
            INNER_VALUE => return self.inner_set(value),
            EPIN0..CHANNELS_END => {
                let is_iso = (offset - EPIN0) % (EPOUT0 - EPIN0) / CHANNEL == ISO as u32;
                let (channel, register) = self.channel(offset)?;
                let most = if is_iso { ISO_BUFFER } else { BUFFER };
                if register == 4 && value > most {
                    return Err(Refused::Undefined(
                        "a MAXCNT of the USBD above 64, or above 1023 for an isochronous endpoint",
                    ));
                }
                channel.write(register, value)?;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        self.clone_from(initial);
        self.needs_workaround = cause == Reset::Software;
    }
}

/// What the USBD does over time: the interface, EasyDMA, and the bus.
pub(crate) async fn run(cx: Cx) {
    let parts: [Pin<Box<dyn Future<Output = ()> + Send>>; 3] =
        [Box::pin(interface::run(cx)), Box::pin(transfers_run(cx)), Box::pin(bus::run(cx))];
    first(parts).await;
}

/// Do the transfers by EasyDMA.
async fn transfers_run(cx: Cx) {
    loop {
        let (transfer, data) = cx.regs(|block| {
            let usbd = &block.model;
            let number = usbd.transfer.map_or(0, |transfer| transfer.endpoint.number);
            (usbd.transfer, usbd.out[number].data.clone().unwrap_or_default())
        });
        let Some(transfer) = transfer else {
            cx.written().await;
            continue;
        };
        let end = transfer.address + transfer.size;
        let mut moved = data;
        if transfer.endpoint.is_in {
            moved.clear();
        }
        let mut address = transfer.address;
        while address < end {
            // By words where it can.
            let is_word = address.is_multiple_of(4) && end - address >= 4;
            let (size, count) = if is_word { (Size::Word, 4) } else { (Size::Byte, 1) };
            if transfer.endpoint.is_in {
                let read = cx.bus_read(address, size).await.expect("the buffer is in the RAM");
                moved.extend(&read.to_le_bytes()[..count]);
            } else {
                let first = (address - transfer.address) as usize;
                let mut bytes = [0; 4];
                bytes[..count].copy_from_slice(&moved[first..first + count]);
                let written = cx.bus_write(address, size, u32::from_le_bytes(bytes)).await;
                written.expect("the buffer is in the RAM");
            }
            address += count as u32;
        }
        act(cx, |usbd, io| {
            usbd.transfer_end(transfer, moved, io);
            Ok(())
        });
    }
}

/// Change the registers as the bus or EasyDMA has it.
fn act(cx: Cx, act: impl FnOnce(&mut Usbd, &mut Io) -> Result<(), Refused>) {
    cx.access(|block, bus| block.drive(bus, act));
}
