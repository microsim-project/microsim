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
//! # Clocks and timing
//!
//! The USBD counts the 48 MHz of its PLL, which here always runs. The HFXO has
//! to run while the device is to answer: "The USBD will not be able to respond
//! to USB traffic unless HFXO is enabled and stable" (section 6.35.7.1). A
//! token to the device without it is a fault.
//!
//! READY comes [`READY_AFTER`] the write to ENABLE. EasyDMA takes no time, as
//! with the other peripherals. Disabling the USBD takes none either, and
//! returns the registers that only an enabled USBD has to their reset values.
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
//! # What has no model, and faults
//!
//! The endpoints but endpoint 0, the frame counter, the low power mode, and
//! driving D+ and D- by DPDMDRIVE.

mod bus;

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

/// RUSB,PU,IDLE, the pull-up on D+ in ohms, typical (section 6.35.14.1). The
/// one for an active bus, of 2300 ohms, has no model.
const PULL_UP: Electrical = Electrical { pull_up: 1200.0, ..Electrical::PLACEHOLDER };

/// The size of the buffer of an endpoint.
const BUFFER: u32 = 64;

const STARTEPIN0: u32 = 0x004;
const STARTEPOUT0: u32 = 0x028;
const EP0RCVOUT: u32 = 0x04C;
const EP0STATUS: u32 = 0x050;
const EP0STALL: u32 = 0x054;

const USBRESET: u32 = 0x100;
const STARTED: u32 = 0x104;
const ENDEPIN0: u32 = 0x108;
const EP0DATADONE: u32 = 0x128;
const ENDISOIN: u32 = 0x12C;
const ENDEPOUT0: u32 = 0x130;
const ENDISOOUT: u32 = 0x150;
const SOF: u32 = 0x154;
const USBEVENT: u32 = 0x158;
const EP0SETUP: u32 = 0x15C;
const EPDATA: u32 = 0x160;

const EVENTCAUSE: u32 = 0x400;
const EPSTATUS: u32 = 0x468;
const USBADDR: u32 = 0x470;
const BMREQUESTTYPE: u32 = 0x480;
const WLENGTHH: u32 = 0x49C;
const SIZE_EPOUT0: u32 = 0x4A0;
const ENABLE: u32 = 0x500;
const USBPULLUP: u32 = 0x504;
const EPIN0: u32 = 0x600;
const EPOUT0: u32 = 0x700;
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

/// The bits of EVENTCAUSE.
const SUSPEND: u32 = 1 << 8;
const RESUME: u32 = 1 << 9;
const READY: u32 = 1 << 11;

/// The bits of EPSTATUS for endpoint 0.
const EPIN0_STARTED: u32 = 1 << 0;
const EPOUT0_STARTED: u32 = 1 << 16;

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
    /// The next OUT may write the buffer.
    is_open: bool,
    /// SIZE.EPOUT[n].
    size: u32,
    toggle: DataPid,
}

impl Endpoint {
    fn new() -> Endpoint {
        Endpoint {
            channel: Channel::default(),
            data: None,
            is_open: false,
            size: 0,
            toggle: DataPid::Data0,
        }
    }

    /// Forget the buffer, and go on with `toggle`.
    fn restart(&mut self, toggle: DataPid) {
        (self.data, self.is_open, self.toggle) = (None, false, toggle);
    }
}

/// A transfer by EasyDMA.
#[derive(Clone, Copy)]
struct Transfer {
    /// To the host, and so from the RAM.
    is_in: bool,
    address: u32,
    size: u32,
}

/// How the device answers a token.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Answer {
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
    is_pulled_up: bool,
    /// The host has reset the device since it was attached.
    is_reset: bool,
    cause: u32,
    epstatus: u32,
    address: u8,
    request: [u8; 8],
    stage: Stage,
    r#in: Endpoint,
    out: Endpoint,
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
            is_pulled_up: false,
            is_reset: false,
            cause: 0,
            epstatus: 0,
            address: 0,
            request: [0; 8],
            stage: Stage::Data,
            r#in: Endpoint::new(),
            out: Endpoint::new(),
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
        self.bus_reset();
    }

    /// A USB reset. "all data endpoints are disabled and the USBADDR reset to
    /// 0" (section 6.35.6).
    fn bus_reset(&mut self) {
        (self.address, self.stage) = (0, Stage::Data);
        self.r#in.restart(DataPid::Data0);
        self.out.restart(DataPid::Data0);
    }

    /// A SETUP with `request`, after which the data and the status stage start
    /// with DATA1 (USB 2.0 section 8.5.3).
    fn setup(&mut self, request: [u8; 8], io: &mut Io) {
        self.request = request;
        // SET_ADDRESS to the device (USB 2.0 section 9.4.6).
        let is_address = request[..2] == [0x00, 0x05];
        self.stage = if is_address { Stage::Address(request[2] & 0x7F) } else { Stage::Data };
        self.r#in.restart(DataPid::Data1);
        self.out.restart(DataPid::Data1);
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

    /// The answer to a token to endpoint 0 for an IN or an OUT.
    fn answer(&self, is_in: bool) -> Answer {
        let status = Answer::Data(DataPid::Data1, Vec::new());
        match self.stage {
            Stage::Stalled => Answer::Stall,
            Stage::Address(_) if is_in => status,
            Stage::Status if is_in && self.is_status_in() => status,
            Stage::Status if !is_in && self.is_status_out() => status,
            Stage::Data if is_in => match &self.r#in.data {
                Some(data) => Answer::Data(self.r#in.toggle, data.clone()),
                None => Answer::Nak,
            },
            Stage::Data if self.out.is_open => Answer::Data(self.out.toggle, Vec::new()),
            _ => Answer::Nak,
        }
    }

    /// The host has acknowledged the answer to an IN.
    fn sent(&mut self, io: &mut Io) {
        match self.stage {
            Stage::Address(address) => (self.address, self.stage) = (address, Stage::Data),
            Stage::Data => {
                self.r#in.data = None;
                self.r#in.toggle = self.r#in.toggle.other();
                io.event(EP0DATADONE);
            }
            _ => {}
        }
    }

    /// The device has acknowledged `data` from an OUT.
    fn received(&mut self, data: Vec<u8>, io: &mut Io) -> Result<(), Refused> {
        if self.stage != Stage::Data {
            return match data[..] {
                [] => Ok(()),
                _ => Err(Refused::Undefined("a status stage of the USBD's endpoint 0 with data")),
            };
        }
        if data.len() > BUFFER as usize {
            return Err(Refused::Undefined("an OUT to the USBD of more than 64 bytes"));
        }
        self.out.size = data.len() as u32;
        self.out.data = Some(data);
        self.out.is_open = false;
        self.out.toggle = self.out.toggle.other();
        io.event(EP0DATADONE);
        Ok(())
    }

    /// Start a transfer by EasyDMA for endpoint 0.
    fn transfer_start(&mut self, is_in: bool, io: &mut Io) -> Result<(), Refused> {
        if self.transfer.is_some() {
            return Err(Refused::Undefined("a transfer by the USBD's EasyDMA during another"));
        }
        let endpoint = if is_in { &mut self.r#in } else { &mut self.out };
        let buffer = endpoint.channel.buffer(self.ram)?;
        let size = match &endpoint.data {
            _ if is_in => buffer.size,
            Some(data) => buffer.size.min(data.len() as u32),
            None => {
                return Err(Refused::Undefined(
                    "a transfer from an endpoint of the USBD that has received nothing",
                ));
            }
        };
        self.transfer = Some(Transfer { is_in, address: buffer.address, size });
        self.epstatus |= if is_in { EPIN0_STARTED } else { EPOUT0_STARTED };
        io.event(STARTED);
        Ok(())
    }

    /// The transfer is over. `data` is what it read from the RAM.
    fn transfer_end(&mut self, transfer: Transfer, data: Vec<u8>, io: &mut Io) {
        self.transfer = None;
        let endpoint = if transfer.is_in { &mut self.r#in } else { &mut self.out };
        endpoint.channel.amount = transfer.size;
        endpoint.data = transfer.is_in.then_some(data);
        io.event(if transfer.is_in { ENDEPIN0 } else { ENDEPOUT0 });
    }

    /// The channel with the register at `offset`, and the register's offset in
    /// it.
    fn channel(&mut self, offset: u32) -> Result<(&mut Channel, u32), Refused> {
        match offset {
            EPIN0..0x60C => Ok((&mut self.r#in.channel, offset - EPIN0)),
            EPOUT0..0x70C => Ok((&mut self.out.channel, offset - EPOUT0)),
            _ => Err(Refused::NoModel),
        }
    }

    /// "Some of the registers in USBD cannot be accessed" (section 6.35.12).
    fn check(&self) -> Result<(), Refused> {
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

    fn silent() -> Vec<u32> {
        let ends = (ENDEPIN0 + 4..EP0DATADONE).chain(ENDEPOUT0 + 4..ENDISOOUT).step_by(4);
        ends.chain([ENDISOIN, ENDISOOUT, EPDATA]).collect()
    }

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        self.check()?;
        match task {
            STARTEPIN0 => return self.transfer_start(true, io),
            STARTEPOUT0 => return self.transfer_start(false, io),
            EP0STATUS | EP0STALL if matches!(self.stage, Stage::Address(_)) => {
                return Err(Refused::Undefined(
                    "a status stage or a stall by firmware for a SET_ADDRESS, which the USBD \
                     handles by itself",
                ));
            }
            EP0RCVOUT => self.out.is_open = true,
            EP0STATUS => self.stage = Stage::Status,
            EP0STALL => self.stage = Stage::Stalled,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        self.transfer.is_some()
    }

    fn next(&self, _: &Io) -> Option<u64> {
        match self.state {
            State::Enabling(ready) => Some(ready),
            _ => None,
        }
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.state = State::Ready;
        self.event(READY, io);
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        if is_limited(offset) {
            self.check()?;
        }
        Ok(match offset {
            EVENTCAUSE => self.cause,
            EPSTATUS => self.epstatus,
            USBADDR => self.address.into(),
            BMREQUESTTYPE..=WLENGTHH => self.request[(offset - BMREQUESTTYPE) as usize / 4].into(),
            SIZE_EPOUT0 => self.out.size,
            ENABLE => u32::from(self.state != State::Disabled),
            USBPULLUP => self.is_pulled_up.into(),
            EPIN0.. => {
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
            ENABLE | USBPULLUP if value > 1 => {
                return Err(Refused::Undefined("a reserved value of ENABLE or USBPULLUP"));
            }
            ENABLE => return self.enable(value == 1, io),
            USBPULLUP => self.is_pulled_up = value == 1,
            TASKS_IN_DMA if matches!(value, 0 | TASKS_IN_DMA_ON) => {}
            EPIN0.. => {
                let (channel, register) = self.channel(offset)?;
                if register == 4 && value > BUFFER {
                    return Err(Refused::Undefined("a MAXCNT of the USBD above 64"));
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
            (usbd.transfer, usbd.out.data.clone().unwrap_or_default())
        });
        let Some(transfer) = transfer else {
            cx.written().await;
            continue;
        };
        let addresses = transfer.address..transfer.address + transfer.size;
        let mut read = Vec::new();
        if transfer.is_in {
            for address in addresses {
                let byte = cx.bus_read(address, Size::Byte).await;
                read.push(byte.expect("the buffer is in the RAM") as u8);
            }
        } else {
            for (address, byte) in addresses.zip(data) {
                let written = cx.bus_write(address, Size::Byte, byte.into()).await;
                written.expect("the buffer is in the RAM");
            }
        }
        act(cx, |usbd, io| {
            usbd.transfer_end(transfer, read, io);
            Ok(())
        });
    }
}

/// Change the registers as the bus or EasyDMA has it.
fn act(cx: Cx, act: impl FnOnce(&mut Usbd, &mut Io) -> Result<(), Refused>) {
    cx.access(|block, bus| block.drive(bus, act));
}
