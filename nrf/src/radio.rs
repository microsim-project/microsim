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
//! The times of a sender are those of an nRF52840-QIAA-D. By default it ramps
//! up in less than the 140 µs of section 6.20.15.8: see [`TX_RAMP_UP`] and
//! [`RX_RAMP_UP`]. The first bit goes out [`FIRST_BIT`] after the START.
//! PAYLOAD and END come with the last bit of what they name, and ADDRESS a bit
//! before that. The jitter of section 6.20.15.10 is left out.
//!
//! A receiver has the same times up to READY. Its events come with the end of
//! the last bit before each, as there is no measurement of them.
//!
//! By that chip TIFS places READY, which comes a fixed time before the interval
//! is over: see [`Radio::spaced`]. An answer to a packet that was received has
//! its first bit on the air TIFS after the END, by section 6.20.9.
// TODO: measure on hardware the events of a receiver, and its answer, with a
// second radio.
//!
//! # Receiving
//!
//! A receiver takes the packets that follow one of its addresses, if they are
//! at least as strong as the typical sensitivity of section 6.20.15.5, and
//! stronger than the other signals around it by what section 6.20.15.6 says:
//! see [`link`]. One that only just is, by less than the ±4 dB of a sender's
//! power, is a finding too, as is one of which the receiver missed a part of
//! the preamble. Noise never has an address in it. Where a signal ends within a
//! packet, or another is too strong, the receiver takes random bits, which
//! follow from the simulation's seed.
//!
//! A receiver hears of bits once their sender adds them to the air, up to eight
//! at once. So its events come later by up to seven bits if the sender does not
//! add them field by field, as this model does.
//!
//! # Tasks in other states
//!
//! Figure 116 has no arrow for some tasks in some states, which "may lead to
//! incorrect behaviour". That chip ignores a START, a STOP, a TXEN and an RXEN
//! in most of them, and so does this. Otherwise:
//!
//! - a DISABLE in DISABLED gives DISABLED once more
//! - a START in TXRU takes effect once it has ramped up. The chip sent the
//!   packet, and STATE stayed TXRU at first
//! - a TXEN in RX ramps up to send
//! - an RSSISTART gives RSSIEND in any state. Reading RSSISAMPLE after one
//!   outside of RX is a finding
//!
//! # What is a fault
//!
//! What the document does not define: an RXEN in TXRU and TX, and a TXEN in
//! RXRU, after which the chip's events and STATE did not fit each other, and a
//! task while the RADIO is being disabled. So is sending, and starting to
//! receive, without the HFXO. An RXEN without it works on that chip, and is a
//! finding.
//!
//! So is a write of the configuration while a packet is sent or received, but
//! of the registers that the document says are double-buffered, and a PLEN that
//! does not belong to the mode.
//!
//! By erratum 245 (4413_679 v1.4 section 3.50), receiving with whitening and
//! the address in the CRC fails. Here it is a fault.
//!
//! The interframe spacing is a finding where the document does not vouch for
//! it: in Nordic's modes, and if it is shorter than the RADIO takes to turn
//! around. It worked on that chip down to 100 µs, and a shorter one is a fault.
//! An RSSI that is not accurate is a finding. So is one of a channel without a
//! signal, which read as about 100 there.
//!
//! The long range modes and that of IEEE 802.15.4 have no model.
// TODO: check on hardware when the first bit comes after a START in TXRU, what
// the tasks do in TXDISABLE and RXDISABLE, when
// DEVMATCH and DEVMISS come, and DEVMISS with a payload shorter than an
// address.

mod link;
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
const DEVMATCH: u32 = 0x114;
const DEVMISS: u32 = 0x118;
const RSSIEND: u32 = 0x11C;
const BCMATCH: u32 = 0x128;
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
const DAI: u32 = 0x410;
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
const RSSISAMPLE: u32 = 0x548;
const STATE: u32 = 0x550;
const DATAWHITEIV: u32 = 0x554;
const BCC: u32 = 0x560;
const DAB: u32 = 0x600;
const DAB_END: u32 = 0x61C;
const DAP: u32 = 0x620;
const DAP_END: u32 = 0x63C;
const DACNF: u32 = 0x640;
const MODECNF0: u32 = 0x650;
const POWER: u32 = 0xFFC;

/// The cycles of a microsecond.
const US: u64 = 64;

/// tTXEN and tRXEN, which section 6.20.15.8 has as 140 µs, and as 40 µs with
/// the fast ramp-up: 129.4 µs, 124.4 µs and 40.4 µs.
const TX_RAMP_UP: u64 = 8_280;
const RX_RAMP_UP: u64 = 7_960;
const RAMP_UP_FAST: u64 = 2_584;

/// The time from the DISABLE of a receiver to DISABLED, for which that section
/// has 0. It was 0.3 to 0.4 µs.
const RX_DISABLE: u64 = 24;

/// The time from START to the first bit.
const FIRST_BIT: u64 = 16;

/// The time by which BCMATCH comes after the bit that it counts to.
const MATCH_DELAY: u64 = 4;

/// The shortest TIFS that has been measured.
const TIFS_LEAST: u32 = 100;

/// RSSIPERIOD, 0.25 µs.
const RSSI_PERIOD: u64 = US / 4;

/// The shortcuts that the interframe spacing needs.
const END_DISABLE: u32 = 1;
const DISABLED_TXEN: u32 = 2;
const DISABLED_RXEN: u32 = 3;

/// The states of figure 116, with the values of STATE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Disabled = 0,
    RxRu = 1,
    RxIdle = 2,
    Rx = 3,
    RxDisable = 4,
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
    /// The cycle and the time of its START, or of its first bit if it is sent.
    start: u64,
    time: Time,
}

/// The addresses of the device address match.
#[derive(Clone, Copy, Default)]
struct Devices {
    /// DAB and DAP.
    bases: [u32; 8],
    prefixes: [u32; 8],
    dacnf: u32,
}

/// The bit counter.
#[derive(Clone, Copy, Default)]
struct Counter {
    /// The cycle of its BCSTART, if it counts.
    start: Option<u64>,
    bcc: u32,
    /// The cycle at which it will have counted BCC bits, if that is to come.
    due: Option<u64>,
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
    /// Whether the running packet is past its address.
    has_address: bool,
    tifs: u32,
    /// The cycle of the END from which TIFS counts, and whether that packet was
    /// sent.
    spaced_from: Option<(u64, bool)>,
    /// A START has come while it ramps up to send.
    is_starting: bool,
    counter: Counter,
    devices: Devices,
    dai: u32,
    /// The cycle at which RSSIEND comes.
    rssi_due: Option<u64>,
    rssisample: u32,
    /// RSSISAMPLE is of a receiver.
    is_rssi_valid: bool,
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
            has_address: false,
            tifs: 0,
            spaced_from: None,
            is_starting: false,
            counter: Counter::default(),
            devices: Devices::default(),
            dai: 0,
            rssi_due: None,
            rssisample: 0,
            is_rssi_valid: true,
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
        match (self.state, to_send) {
            (State::TxRu | State::TxIdle | State::Tx, true)
            | (State::RxRu | State::RxIdle | State::Rx, false) => return Ok(()),
            (State::Disabled, _) | (State::TxIdle, false) | (State::RxIdle | State::Rx, true) => {}
            _ => {
                return Err(Refused::Undefined(
                    "a TXEN or an RXEN of the RADIO that ramps up, sends or is being disabled",
                ));
            }
        }
        if to_send {
            Radio::hfxo_check(io)?;
        } else if Radio::hfxo_check(io).is_err() {
            io.undocumented("the RADIO's task RXEN without the HFXO");
        }
        self.packet_end();
        self.mode = Mode::new(self.registers.mode)?;
        if self.state == State::TxIdle {
            if !to_send {
                let by = "going from TX to RX without DISABLE, erratum 204,";
                io.bus.report(Finding::erratum(io.bus.time(), by));
            }
            io.bus.air_change(AirChange::End);
        }
        self.state = if to_send { State::TxRu } else { State::RxRu };
        let ramp_up = match (self.modecnf0 & 1, to_send) {
            (1, _) => RAMP_UP_FAST,
            (_, true) => TX_RAMP_UP,
            (_, false) => RX_RAMP_UP,
        };
        let ready = io.bus.cycle + ramp_up;
        self.due = Some(ready);
        let short = if to_send { DISABLED_TXEN } else { DISABLED_RXEN };
        if let Some((end, was_sent)) = self.spaced_from.take()
            && io.is_short(short)
        {
            if self.tifs < TIFS_LEAST {
                return Err(Refused::Undefined("a TIFS of the RADIO below 100 µs"));
            }
            // "TIFS is qualified for use in" the other modes.
            if matches!(self.mode, Mode::Nrf1M | Mode::Nrf2M) {
                io.undocumented("a TIFS in one of Nordic's modes of the RADIO");
            }
            let spaced = self.spaced(end, was_sent, to_send);
            if spaced < ready {
                io.undocumented("a TIFS shorter than the RADIO's turnaround time");
            }
            self.due = Some(spaced);
        }
        Ok(())
    }

    /// The cycle of READY by TIFS after a packet that ended at the cycle `end`.
    ///
    /// On an nRF52840-QIAA-D a sender that had sent was ready 3.5 µs before the
    /// interval was over, and a receiver 8.5 µs at 1 Mbit/s and 6 µs at
    /// 2 Mbit/s.
    fn spaced(&self, end: u64, was_sent: bool, to_send: bool) -> u64 {
        let before = match (to_send, was_sent) {
            // The first bit comes as the interval is over.
            (true, false) => FIRST_BIT,
            (true, true) => 7 * US / 2,
            (false, _) if self.mode.rate() == 1 => 17 * US / 2,
            (false, _) => 6 * US,
        };
        end + u64::from(self.tifs) * US - before
    }

    fn start(&mut self, io: &mut Io) -> Result<(), Refused> {
        let is_sent = match self.state {
            State::TxIdle => true,
            State::RxIdle => false,
            State::TxRu => {
                self.is_starting = true;
                return Ok(());
            }
            State::Disabled | State::RxRu | State::Rx | State::Tx => return Ok(()),
            State::RxDisable | State::TxDisable => {
                return Err(Refused::Undefined("a START of the RADIO that is being disabled"));
            }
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
        if !is_sent && self.devices.dacnf & 0xFF != 0 && !format.can_match_devices() {
            return Err(Refused::Undefined(
                "a device address match without an S0, or with the most significant bit first",
            ));
        }
        self.state = if is_sent { State::Tx } else { State::Rx };
        self.has_address = false;
        self.started += 1;
        let (number, start) = (self.started, io.bus.cycle + if is_sent { FIRST_BIT } else { 0 });
        let time = io.bus.clock.time_of_edge(start);
        self.running = Some(Operation { number, is_sent, format, start, time });
        Ok(())
    }

    fn stop(&mut self) -> Result<(), Refused> {
        self.state = match self.state {
            State::Tx => State::TxIdle,
            State::Rx => State::RxIdle,
            State::TxRu if self.is_starting => {
                return Err(Refused::Undefined("a STOP of the RADIO after a START in TXRU"));
            }
            State::RxDisable | State::TxDisable => {
                return Err(Refused::Undefined("a STOP of the RADIO that is being disabled"));
            }
            _ => return Ok(()),
        };
        self.packet_end();
        Ok(())
    }

    /// Nothing is left of the packet: "The bit counter will stop and reset on
    /// BCSTOP, STOP, END and DISABLE tasks."
    fn packet_end(&mut self) {
        self.running = None;
        self.counter_stop();
    }

    fn counter_stop(&mut self) {
        (self.counter.start, self.counter.due) = (None, None);
    }

    fn counter_start(&mut self, io: &Io) -> Result<(), Refused> {
        if self.running.is_none() || !self.has_address {
            return Err(Refused::Undefined("a BCSTART of the RADIO before the ADDRESS event"));
        }
        // That chip ignores one of a counter that counts.
        if self.counter.start.is_some() {
            return Ok(());
        }
        self.counter.start = Some(io.bus.cycle);
        self.counter_aim(io);
        Ok(())
    }

    /// Find when the counter reaches BCC, if it has not.
    fn counter_aim(&mut self, io: &Io) {
        let Counter { start, bcc, .. } = self.counter;
        let due = start.map(|start| start + u64::from(bcc) * self.mode.bit() + MATCH_DELAY);
        self.counter.due = due.filter(|&due| due > io.bus.cycle);
    }

    fn rssi_take(&mut self, io: &mut Io) {
        // "For the RSSI sample to be valid, the RADIO has to be enabled in
        // receive mode (RXEN task) and the reception has to be started".
        self.is_rssi_valid = self.state == State::Rx;
        if !self.is_rssi_valid {
            io.event(RSSIEND);
            return;
        }
        let (now, me) = (io.bus.time(), io.bus.component());
        let frequency = self.registers.carrier(self.mode).frequency;
        let (sample, why) = link::rssi(io.bus.air(), frequency, me, now);
        if let Some(why) = why {
            io.bus.report(Finding::reception(now, why));
        }
        self.rssisample = sample;
        io.event(RSSIEND);
    }

    /// The address of the running packet is out, or in.
    fn address_pass(&mut self, io: &mut Io) {
        self.has_address = true;
        io.event(ADDRESS);
    }

    /// Look for the device whose address came in, with the TxAdd bit of its
    /// packet. There is none if the payload is too short.
    fn device_match(&mut self, io: &mut Io, device: Option<(u64, bool)>) {
        let Devices { bases, prefixes, dacnf } = self.devices;
        if dacnf & 0xFF == 0 {
            return;
        }
        let found = (0..8).filter(|n| dacnf >> n & 1 == 1).find(|&n| {
            let address = u64::from(bases[n]) | u64::from(prefixes[n]) << 32;
            device == Some((address, dacnf >> (8 + n) & 1 == 1))
        });
        if let Some(n) = found {
            self.dai = n as u32;
        }
        io.event(if found.is_some() { DEVMATCH } else { DEVMISS });
    }

    fn disable(&mut self, io: &mut Io) -> Result<(), Refused> {
        match self.state {
            State::TxRu | State::TxIdle | State::Tx => {
                self.state = State::TxDisable;
                // tTXDIS, which section 6.20.15.8 has as 6 and 4 µs and was
                // 0.25 µs longer.
                let time = if self.mode.rate() == 1 { 6 * US } else { 4 * US };
                self.due = Some(io.bus.cycle + time + US / 4);
            }
            State::RxRu | State::RxIdle | State::Rx => {
                self.state = State::RxDisable;
                self.due = Some(io.bus.cycle + RX_DISABLE);
            }
            State::Disabled => {
                self.disabled(io);
                return Ok(());
            }
            State::RxDisable | State::TxDisable => {
                return Err(Refused::Undefined("a DISABLE of the RADIO that is being disabled"));
            }
        }
        self.is_starting = false;
        self.packet_end();
        self.rssi_due = None;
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
        let operation = self.running.expect("only a packet that is running ends");
        self.packet_end();
        // "TIFS is only enforced if END_DISABLE and DISABLED_TXEN or
        // END_DISABLE and DISABLED_RXEN shortcuts are enabled", and not with
        // the fast ramp-up.
        let repeats = io.is_short(DISABLED_TXEN) || io.is_short(DISABLED_RXEN);
        let is_spaced = self.tifs > 0 && self.modecnf0 & 1 == 0;
        self.spaced_from = (is_spaced && repeats && io.is_short(END_DISABLE))
            .then_some((io.bus.cycle, operation.is_sent));
        self.state = if operation.is_sent { State::TxIdle } else { State::RxIdle };
        io.event(END);
        // Section 6.20.14.36 has it in other modes, but it comes in all.
        if operation.is_sent {
            io.event(PHYEND);
        }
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
            DAB..=DAB_END => (&mut self.devices.bases[(offset - DAB) as usize / 4], u32::MAX),
            DAP..=DAP_END => (&mut self.devices.prefixes[(offset - DAP) as usize / 4], 0xFFFF),
            DACNF => (&mut self.devices.dacnf, 0xFFFF),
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
        (END_DISABLE, END, DISABLE),
        (DISABLED_TXEN, DISABLED, TXEN),
        (DISABLED_RXEN, DISABLED, RXEN),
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
            RSSISTART => {
                self.rssi_due = Some(io.bus.cycle + RSSI_PERIOD);
                Ok(())
            }
            RSSISTOP => {
                self.rssi_due = None;
                Ok(())
            }
            BCSTART => self.counter_start(io),
            BCSTOP => {
                self.counter_stop();
                Ok(())
            }
            _ => Err(Refused::Unmodelled("the RADIO's tasks for IEEE 802.15.4")),
        }
    }

    fn next(&self, _: &Io) -> Option<u64> {
        [self.due, self.counter.due, self.rssi_due].into_iter().flatten().min()
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        let first = self.next(io);
        if self.counter.due.take_if(|due| Some(*due) == first).is_some() {
            io.event(BCMATCH);
            return Ok(());
        }
        if self.rssi_due.take_if(|due| Some(*due) == first).is_some() {
            self.rssi_take(io);
            return Ok(());
        }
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
                if std::mem::take(&mut self.is_starting) {
                    self.start(io)?;
                    io.wake();
                }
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
            State::RxDisable => self.disabled(io),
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
            DAI => self.dai,
            PDUSTAT => self.is_truncated.into(),
            PACKETPTR => self.registers.packetptr,
            FREQUENCY => self.registers.frequency,
            TXPOWER => self.registers.txpower,
            MODE => self.registers.mode,
            TIFS => self.tifs,
            BCC => self.counter.bcc,
            RSSISAMPLE => {
                if !self.is_rssi_valid {
                    io.undocumented("the RADIO's RSSISAMPLE after an RSSISTART outside of RX");
                }
                self.rssisample
            }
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
            CRCSTATUS | RXMATCH | RXCRC | DAI | PDUSTAT | RSSISAMPLE | STATE => {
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
            TIFS if value > 0x3FF => {
                return Err(Refused::Undefined("a reserved bit of the RADIO's TIFS"));
            }
            TIFS => self.tifs = value,
            BCC => {
                self.counter.bcc = value;
                self.counter_aim(io);
            }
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
