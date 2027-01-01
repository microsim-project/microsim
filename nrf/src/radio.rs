//! RADIO, the 2.4 GHz radio.
//!
//! 4413_417 v1.11 section 6.20. It sends and receives packets at 1 and
//! 2 Mbit/s, in Nordic's modes and those of Bluetooth Low Energy, through the
//! air of the simulation: see [`microsim_core::sim::air`]. Here are its states
//! and registers. What a packet is like is in [`packet`], and what happens from
//! START to END in [`transmit`] and [`receive`].
//!
//! # Timing
//!
//! Ramping up and disabling take the time of section 6.20.15.8, without the
//! jitter of section 6.20.15.10. The first bit goes out at the START, and
//! each event comes with the end of the last bit before it. The document gives
//! no delay of either.
// TODO: measure on hardware the delay from START to the first bit, and of the
// events of a receiver.
//!
//! # Receiving
//!
//! A receiver takes the packets that follow one of its addresses, if they are
//! at least as strong as the typical sensitivity of section 6.20.15.5. One that
//! is not stronger than that by the ±4 dB of a sender's power is a finding too,
//! as is one of which the receiver missed a part of the preamble. Noise never
//! has an address in it. Where a signal ends within a packet, the receiver
//! takes random bits, which follow from the simulation's seed.
//!
//! A receiver hears of bits once their sender adds them to the air, up to eight
//! at once. So its events come later by up to seven bits if the sender does not
//! add them field by field, as this model does.
//!
//! # What is a fault
//!
//! What the document does not define: a task in a state that has no arrow for
//! it in figure 116, which "may lead to incorrect behaviour", and using the
//! RADIO without the HFXO. So is a write of the configuration while a packet is
//! sent or received, but of the registers that the document says are
//! double-buffered, and a PLEN that does not belong to the mode.
//!
//! By erratum 245 (4413_679 v1.4 section 3.50), receiving with whitening and
//! the address in the CRC fails. Here it is a fault.
//!
//! The long range modes, that of IEEE 802.15.4, the RSSI, the bit counter, the
//! device address match and the interframe spacing have no model. Nor have two
//! signals at once: receiving then is a fault.
// TODO: check on hardware what the tasks do in the other states, above all
// DISABLE in DISABLED.

mod packet;
mod receive;
mod transmit;

use std::future::poll_fn;
use std::pin::{Pin, pin};
use std::task::Poll;

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Size};
use microsim_core::sim::air::AirChange;
use microsim_core::sim::{Time, join};
use packet::{Format, Mode, Registers};

use crate::Shared;
use crate::aes::buffer_check;
use crate::interface::{self, Block, Io, Model, Refused, Short};
use crate::nvmc::Area;
use crate::rng::Noise;

const TXEN: u32 = 0x000;
const RXEN: u32 = 0x004;
const START: u32 = 0x008;
const STOP: u32 = 0x00C;
const DISABLE: u32 = 0x010;
const RSSISTART: u32 = 0x014;
const RSSISTOP: u32 = 0x018;
const BCSTART: u32 = 0x01C;
const BCSTOP: u32 = 0x020;
const EDSTART: u32 = 0x024;
const CCASTART: u32 = 0x02C;

const READY: u32 = 0x100;
const ADDRESS: u32 = 0x104;
const PAYLOAD: u32 = 0x108;
const END: u32 = 0x10C;
const DISABLED: u32 = 0x110;
const CRCOK: u32 = 0x130;
const CRCERROR: u32 = 0x134;
const FRAMESTART: u32 = 0x138;
const EDEND: u32 = 0x13C;
const CCAIDLE: u32 = 0x144;
const CCABUSY: u32 = 0x148;
const TXREADY: u32 = 0x154;
const RXREADY: u32 = 0x158;
const PHYEND: u32 = 0x16C;

const CRCSTATUS: u32 = 0x400;
const RXMATCH: u32 = 0x408;
const RXCRC: u32 = 0x40C;
const PDUSTAT: u32 = 0x414;
const PACKETPTR: u32 = 0x504;
const FREQUENCY: u32 = 0x508;
const TXPOWER: u32 = 0x50C;
const MODE: u32 = 0x510;
const PCNF0: u32 = 0x514;
const PCNF1: u32 = 0x518;
const BASE0: u32 = 0x51C;
const BASE1: u32 = 0x520;
const PREFIX0: u32 = 0x524;
const PREFIX1: u32 = 0x528;
const TXADDRESS: u32 = 0x52C;
const RXADDRESSES: u32 = 0x530;
const CRCCNF: u32 = 0x534;
const CRCPOLY: u32 = 0x538;
const CRCINIT: u32 = 0x53C;
const TIFS: u32 = 0x544;
const STATE: u32 = 0x550;
const DATAWHITEIV: u32 = 0x554;
const MODECNF0: u32 = 0x650;
const POWER: u32 = 0xFFC;

/// The cycles of a microsecond.
const US: u64 = 64;

/// Section 6.20.15.8: tTXEN and tRXEN, and those with the fast ramp-up.
const RAMP_UP: u64 = 140 * US;
const RAMP_UP_FAST: u64 = 40 * US;

/// The states of figure 116, with the values of STATE. RXDISABLE has no length
/// at 1 and 2 Mbit/s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Disabled = 0,
    RxRu = 1,
    RxIdle = 2,
    Rx = 3,
    TxRu = 9,
    TxIdle = 10,
    Tx = 11,
    TxDisable = 12,
}

/// A packet that is being sent, or that the RADIO waits for.
#[derive(Clone, Copy)]
struct Operation {
    /// Which one since the chip was built, to tell it from the one before.
    number: u64,
    is_sent: bool,
    format: Format,
    /// The cycle and the time of its START.
    start: u64,
    time: Time,
}

/// What came of a packet.
#[derive(Clone, Copy)]
struct Reception {
    crc: u32,
    is_intact: bool,
}

#[derive(Clone)]
pub(crate) struct Radio {
    ram: Area,
    is_on: bool,
    registers: Registers,
    modecnf0: u32,
    state: State,
    /// The mode of the last TXEN or RXEN: MODE is "double-buffered and sampled
    /// at the TXEN or RXEN task".
    mode: Mode,
    /// The cycle at which it has ramped up, or is disabled.
    due: Option<u64>,
    running: Option<Operation>,
    /// How many packets were started.
    started: u64,
    noise: Noise,
    last: Reception,
    rxmatch: u32,
    is_truncated: bool,
}

impl Radio {
    /// The RADIO of a chip with this RAM, whose noise follows from `seed`.
    pub fn new(ram: Area, seed: u64) -> Radio {
        Radio {
            ram,
            is_on: true,
            registers: Registers {
                packetptr: 0,
                frequency: 2,
                txpower: 0,
                mode: 0,
                pcnf0: 0,
                pcnf1: 0,
                base: [0; 2],
                prefix: [0; 2],
                txaddress: 0,
                rxaddresses: 0,
                crccnf: 0,
                crcpoly: 0,
                crcinit: 0,
                datawhiteiv: 0x40,
            },
            modecnf0: 0x200,
            state: State::Disabled,
            mode: Mode::Nrf1M,
            due: None,
            running: None,
            started: 0,
            noise: Noise::new(seed),
            last: Reception { crc: 0, is_intact: false },
            rxmatch: 0,
            is_truncated: false,
        }
    }

    /// Return to the state after a reset, but for what tells packets apart and
    /// for the noise, which does not repeat.
    fn clear(&mut self, initial: &Radio) {
        *self = Radio { started: self.started, noise: self.noise, ..initial.clone() };
    }

    /// Section 5.4.1: "The HFXO must be running to use the RADIO".
    fn hfxo_check(io: &Io) -> Result<(), Refused> {
        if io.bus.shared::<Shared>().hfxo {
            return Ok(());
        }
        Err(Refused::Undefined("using the RADIO while the HFXO does not run"))
    }

    /// Ramp up, to send if `to_send` and to receive otherwise.
    fn enable(&mut self, to_send: bool, io: &mut Io) -> Result<(), Refused> {
        if !matches!(self.state, State::Disabled | State::TxIdle | State::RxIdle) {
            return Err(Refused::Undefined(
                "a TXEN or an RXEN of the RADIO that is neither disabled nor idle",
            ));
        }
        Radio::hfxo_check(io)?;
        self.mode = Mode::new(self.registers.mode)?;
        if self.state == State::TxIdle {
            if !to_send {
                let by = "going from TX to RX without DISABLE, erratum 204,";
                io.bus.report(Finding::erratum(io.bus.time(), by));
            }
            io.bus.air_change(AirChange::End);
        }
        self.state = if to_send { State::TxRu } else { State::RxRu };
        let ramp_up = if self.modecnf0 & 1 == 0 { RAMP_UP } else { RAMP_UP_FAST };
        self.due = Some(io.bus.cycle + ramp_up);
        Ok(())
    }

    fn start(&mut self, io: &mut Io) -> Result<(), Refused> {
        let is_sent = match self.state {
            State::TxIdle => true,
            State::RxIdle => false,
            _ => return Err(Refused::Undefined("a START of the RADIO that is not idle")),
        };
        Radio::hfxo_check(io)?;
        let format = Format::new(self.registers, self.mode)?;
        if !is_sent && format.crc_bytes() == 0 {
            return Err(Refused::Undefined(
                "receiving without a CRC, of which there are no events",
            ));
        }
        if !is_sent && format.is_whitened() && format.crc_has_address() {
            return Err(Refused::Undefined(
                "receiving with whitening and the address in the CRC, which fails (erratum 245)",
            ));
        }
        self.state = if is_sent { State::Tx } else { State::Rx };
        self.started += 1;
        let (number, start, time) = (self.started, io.bus.cycle, io.bus.time());
        self.running = Some(Operation { number, is_sent, format, start, time });
        Ok(())
    }

    fn stop(&mut self) -> Result<(), Refused> {
        self.state = match self.state {
            State::Tx => State::TxIdle,
            State::Rx => State::RxIdle,
            _ => return Err(Refused::Undefined("a STOP of the RADIO without a packet")),
        };
        self.running = None;
        Ok(())
    }

    fn disable(&mut self, io: &mut Io) -> Result<(), Refused> {
        match self.state {
            State::TxRu | State::TxIdle | State::Tx => {
                self.state = State::TxDisable;
                // tTXDIS.
                let time = if self.mode.rate() == 1 { 6 * US } else { 4 * US };
                self.due = Some(io.bus.cycle + time);
            }
            // tRXDIS is 0.
            State::RxRu | State::RxIdle | State::Rx => self.disabled(io),
            State::Disabled | State::TxDisable => {
                return Err(Refused::Undefined("a DISABLE of the RADIO that is disabled"));
            }
        }
        self.running = None;
        Ok(())
    }

    fn disabled(&mut self, io: &mut Io) {
        self.state = State::Disabled;
        self.due = None;
        io.event(DISABLED);
    }

    /// The last bit of the packet is out, or in, with what came of it.
    fn end(&mut self, io: &mut Io, received: Option<Reception>) -> Result<(), Refused> {
        Radio::hfxo_check(io)?;
        let operation = self.running.take().expect("only a packet that is running ends");
        self.state = if operation.is_sent { State::TxIdle } else { State::RxIdle };
        io.event(END);
        if let Some(reception) = received {
            self.last = reception;
            io.event(if reception.is_intact { CRCOK } else { CRCERROR });
        }
        Ok(())
    }

    /// Whether `value` can be written to the configuration register at
    /// `offset`, and the register.
    fn register(&mut self, offset: u32, value: u32) -> Result<&mut u32, Refused> {
        let registers = &mut self.registers;
        let (register, mask) = match offset {
            PCNF0 => (&mut registers.pcnf0, 0x67DF_010F),
            PCNF1 => (&mut registers.pcnf1, 0x0307_FFFF),
            BASE0 => (&mut registers.base[0], u32::MAX),
            BASE1 => (&mut registers.base[1], u32::MAX),
            PREFIX0 => (&mut registers.prefix[0], u32::MAX),
            PREFIX1 => (&mut registers.prefix[1], u32::MAX),
            TXADDRESS => (&mut registers.txaddress, 7),
            RXADDRESSES => (&mut registers.rxaddresses, 0xFF),
            CRCCNF => (&mut registers.crccnf, 0x303),
            CRCPOLY => (&mut registers.crcpoly, 0xFF_FFFF),
            CRCINIT => (&mut registers.crcinit, 0xFF_FFFF),
            DATAWHITEIV => (&mut registers.datawhiteiv, 0x7F),
            MODECNF0 if value >> 8 == 3 => {
                return Err(Refused::Undefined("a reserved value of the RADIO's DTX"));
            }
            MODECNF0 => (&mut self.modecnf0, 0x301),
            _ => return Err(Refused::NoModel),
        };
        if value & !mask != 0 {
            return Err(Refused::Undefined("a write of 1 to a reserved bit of the RADIO"));
        }
        Ok(register)
    }

    /// Turn the RADIO on or off: "The peripheral and its registers will be
    /// reset to its initial state by switching the peripheral off and then back
    /// on again."
    fn power_set(&mut self, value: u32, io: &mut Io) -> Result<(), Refused> {
        match value {
            0 if self.is_on => {
                self.clear(&Radio::new(self.ram, 0));
                self.is_on = false;
                io.reset();
                io.bus.air_change(AirChange::End);
            }
            0 => {}
            1 => self.is_on = true,
            _ => return Err(Refused::Undefined("a reserved bit of the RADIO's POWER")),
        }
        Ok(())
    }

    fn on_check(&self) -> Result<(), Refused> {
        if self.is_on {
            return Ok(());
        }
        Err(Refused::Undefined("using the RADIO while its POWER is off"))
    }
}

impl Model for Radio {
    const SHORTS: &'static [Short] = &[
        (0, READY, START),
        (1, END, DISABLE),
        (2, DISABLED, TXEN),
        (3, DISABLED, RXEN),
        (4, ADDRESS, RSSISTART),
        (5, END, START),
        (6, ADDRESS, BCSTART),
        (8, DISABLED, RSSISTOP),
        (11, RXREADY, CCASTART),
        (12, CCAIDLE, TXEN),
        (13, CCABUSY, DISABLE),
        (14, FRAMESTART, BCSTART),
        (15, READY, EDSTART),
        (16, EDEND, DISABLE),
        (17, CCAIDLE, STOP),
        (18, TXREADY, START),
        (19, RXREADY, START),
        (20, PHYEND, DISABLE),
        (21, PHYEND, START),
    ];

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        self.on_check()?;
        match task {
            TXEN => self.enable(true, io),
            RXEN => self.enable(false, io),
            START => self.start(io),
            STOP => self.stop(),
            DISABLE => self.disable(io),
            RSSISTART | RSSISTOP => Err(Refused::Unmodelled("the RADIO's RSSI")),
            BCSTART | BCSTOP => Err(Refused::Unmodelled("the RADIO's bit counter")),
            _ => Err(Refused::Unmodelled("the RADIO's tasks for IEEE 802.15.4")),
        }
    }

    fn next(&self, _: &Io) -> Option<u64> {
        self.due
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.due = None;
        match self.state {
            State::TxRu => {
                self.state = State::TxIdle;
                // "the RADIO will by default transmit '1's between READY and
                // START, and between END and DISABLED", or what DTX says. None
                // of it is a bit to a receiver.
                io.bus.air_change(AirChange::Start(self.registers.carrier(self.mode)));
                io.event(READY);
                io.event(TXREADY);
            }
            State::RxRu => {
                self.state = State::RxIdle;
                io.event(READY);
                io.event(RXREADY);
            }
            State::TxDisable => {
                io.bus.air_change(AirChange::End);
                self.disabled(io);
            }
            _ => unreachable!("nothing is due in the other states"),
        }
        Ok(())
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        if offset == POWER {
            return Ok(self.is_on.into());
        }
        self.on_check()?;
        Ok(match offset {
            CRCSTATUS => self.last.is_intact.into(),
            RXMATCH => self.rxmatch,
            RXCRC => self.last.crc,
            PDUSTAT => self.is_truncated.into(),
            PACKETPTR => self.registers.packetptr,
            FREQUENCY => self.registers.frequency,
            TXPOWER => self.registers.txpower,
            MODE => self.registers.mode,
            TIFS => 0,
            STATE => self.state as u32,
            MODECNF0 => {
                let by = "a read of MODECNF0, whose DTX is wrong by erratum 248,";
                io.bus.report(Finding::erratum(io.bus.time(), by));
                self.modecnf0
            }
            _ => *self.register(offset, 0)?,
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        if offset == POWER {
            return self.power_set(value, io);
        }
        self.on_check()?;
        let is_busy = matches!(self.state, State::Tx | State::Rx);
        match offset {
            CRCSTATUS | RXMATCH | RXCRC | PDUSTAT | STATE => {
                return Err(Refused::Undefined(
                    "a write of a register of the RADIO that can only be read",
                ));
            }
            PACKETPTR => self.registers.packetptr = value,
            FREQUENCY if value & !0x17F != 0 || value & 0x7F > 100 => {
                return Err(Refused::Undefined("a FREQUENCY of the RADIO above 100"));
            }
            // tTXEN and tRXEN start "after channel FREQUENCY configured".
            FREQUENCY if self.state != State::Disabled => {
                return Err(Refused::Undefined("a write of FREQUENCY while the RADIO is enabled"));
            }
            FREQUENCY => self.registers.frequency = value,
            TXPOWER => {
                let is_power =
                    matches!(value, 0 | 2..=8 | 0xFC | 0xF8 | 0xF4 | 0xF0 | 0xEC | 0xE2 | 0xD8);
                if !is_power {
                    return Err(Refused::Undefined("a reserved value of the RADIO's TXPOWER"));
                }
                if matches!(self.state, State::TxIdle | State::Tx | State::TxDisable) {
                    return Err(Refused::Undefined("a write of TXPOWER while the RADIO sends"));
                }
                self.registers.txpower = value;
            }
            MODE if !matches!(value, 0 | 1 | 3..=6 | 15) => {
                return Err(Refused::Undefined("a reserved value of the RADIO's MODE"));
            }
            MODE => self.registers.mode = value,
            TIFS if value != 0 => {
                return Err(Refused::Unmodelled("the RADIO's interframe spacing"));
            }
            TIFS => {}
            _ => {
                let register = self.register(offset, value)?;
                let value = if offset == DATAWHITEIV { value | 0x40 } else { value };
                if is_busy && *register != value {
                    return Err(Refused::Undefined(
                        "a change of the RADIO's configuration while it sends or receives",
                    ));
                }
                *register = value;
            }
        }
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        self.running.is_some()
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clear(initial);
    }
}

type RadioCx = Cx<Block<Radio>>;

/// What the RADIO does over time: the interface with the states, and the
/// packets.
pub(crate) async fn run(cx: RadioCx) {
    join(packets_run(&cx), interface::run(cx)).await;
}

async fn packets_run(cx: &RadioCx) {
    loop {
        let Some(operation) = cx.regs(|block| block.model.running) else {
            cx.written().await;
            continue;
        };
        let packet = async {
            match operation.is_sent {
                true => transmit::transmit(cx, operation).await,
                false => receive::receive(cx, operation).await,
            }
        };
        unless_stopped(cx, operation.number, packet).await;
    }
}

/// Wait for `packet`, or for its number not to be the one that runs.
async fn unless_stopped(cx: &RadioCx, number: u64, packet: impl Future<Output = ()>) {
    let mut packet = pin!(packet);
    let mut written = cx.written();
    let is_stopped =
        || cx.regs(|block| block.model.running.is_none_or(|running| running.number != number));
    poll_fn(|context| {
        while Pin::new(&mut written).poll(context).is_ready() {
            written = cx.written();
        }
        if is_stopped() || packet.as_mut().poll(context).is_ready() {
            return Poll::Ready(());
        }
        Poll::Pending
    })
    .await;
}

/// Have the registers do something.
fn act(cx: &RadioCx, act: impl FnOnce(&mut Radio, &mut Io) -> Result<(), Refused>) {
    cx.access(|block, bus| block.drive(bus, act));
}

/// Read the byte at `place` by EasyDMA, and go on to the next.
async fn byte_read(cx: &RadioCx, place: &mut u32) -> u8 {
    if !place_check(cx, *place) {
        return 0;
    }
    let read = cx.bus_read(*place, Size::Byte).await;
    *place = place.wrapping_add(1);
    read.expect("the byte is in the RAM") as u8
}

/// Write `byte` to `place` by EasyDMA, and go on to the next.
async fn byte_write(cx: &RadioCx, place: &mut u32, byte: u8) {
    if place_check(cx, *place) {
        let written = cx.bus_write(*place, Size::Byte, byte.into()).await;
        *place = place.wrapping_add(1);
        written.expect("the byte is in the RAM");
    }
}

/// Whether `place` is in the RAM. If not, the run stops.
fn place_check(cx: &RadioCx, place: u32) -> bool {
    let checked = cx.regs(|block| buffer_check(block.model.ram, place, 1));
    act(cx, |_, _| checked);
    checked.is_ok()
}
