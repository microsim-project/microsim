//! SPIS, the SPI slaves with EasyDMA.
//!
//! 4413_417 v1.11 section 6.26. A semaphore says whether the CPU or the slave
//! has the buffers. If the slave can have it when CSN goes low, the transaction
//! is granted. Otherwise it is ignored, and the slave answers with DEF.
//!
//! # Timing
//!
//! MISO is driven, and changes, two to three cycles after the edge of CSN or
//! SCK that has it do so: within the 20 to 59 ns that section 6.26.6.2 gives.
//! The master has to select the slave 1 µs before the first edge of SCK, and
//! CSN has to be high for 300 ns. Less is a finding.
//!
//! # Errata
//!
//! Of 4413_679 v1.4, 214: a slave that is disabled while CSN is low sends wrong
//! data once it is enabled again, unless firmware writes to two addresses
//! without registers. Disabling it then is a fault here, and the writes are let
//! through.
//!
//! # What is a fault
//!
//! What the document does not define: CSN that goes low less than 0.125 µs
//! after RELEASE, a buffer outside the RAM, receiving without a pin for MOSI,
//! and a CSN or SCK without a pin whose input buffer is connected.

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{InputId, Level, NetId};

use crate::easydma::Buffer;
use crate::interface::{Block, Io, Refused, Short};
use crate::pads::{Use, input_read, pin_float, pin_output};
use crate::serial::{Mode, Serial, act};
use crate::spi::{CPHA, CPOL, LSB_FIRST};

const ACQUIRE: u32 = 0x024;
const RELEASE: u32 = 0x028;
const END: u32 = 0x104;
const ENDRX: u32 = 0x110;
const ACQUIRED: u32 = 0x128;
const SEMSTAT: u32 = 0x400;
const STATUS: u32 = 0x440;
const DEF: u32 = 0x55C;
/// What the workaround for erratum 214 writes 1 to.
const ERRATUM_214: [u32; 2] = [0x0A4, 0x0AC];

pub(crate) const END_ACQUIRE: Short = (2, END, ACQUIRE);

/// The signals, in the order of their PSEL registers.
const SCK: usize = 0;
const MISO: usize = 1;
const MOSI: usize = 2;
const CSN: usize = 3;

/// STATUS.
const OVERREAD: u32 = 1;
const OVERFLOW: u32 = 1 << 1;

/// tSPIS,START, "Time from RELEASE task to receive/transmit (CSN active)",
/// 0.125 µs, in cycles.
const START: u64 = 8;
/// tSPIS,SUCSN, "CSN to CLK setup time", 1000 ns.
const SELECT: u64 = 64;
/// tSPIS,CWH, "CSN inactive time", 300 ns.
const DESELECT: u64 = 20;
/// The cycles from when an edge is seen until MISO changes.
const OUTPUT: u64 = 2;

/// SEMSTAT.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Semaphore {
    Free = 0,
    Cpu = 1,
    Slave = 2,
    CpuPending = 3,
}

#[derive(Clone)]
pub(crate) struct Spis {
    semaphore: Semaphore,
    /// The cycle from which on a RELEASE has taken effect.
    released: u64,
    status: u32,
    def: u8,
    /// Since when CSN has been high, if it is.
    deselected: Option<u64>,
    is_selected: bool,
}

impl Spis {
    pub fn new() -> Spis {
        Spis {
            // "The semaphore is by default assigned to the CPU after the SPI
            // slave is enabled."
            semaphore: Semaphore::Cpu,
            released: 0,
            status: 0,
            def: 0,
            deselected: None,
            is_selected: false,
        }
    }

    /// Return to how it is once enabled, but for the registers.
    pub fn idle(&mut self) {
        *self = Spis { status: self.status, def: self.def, ..Spis::new() };
    }

    pub fn is_busy(&self) -> bool {
        self.is_selected
    }

    /// Read a register that only the SPIS has.
    pub fn read(&self, offset: u32) -> Result<u32, Refused> {
        Ok(match offset {
            SEMSTAT => self.semaphore as u32,
            STATUS => self.status,
            DEF => self.def.into(),
            _ => return Err(Refused::NoModel),
        })
    }

    /// Write a register that only the SPIS has, while it `is_off` or not.
    pub fn write(&mut self, offset: u32, value: u32, is_off: bool) -> Result<(), Refused> {
        match offset {
            _ if ERRATUM_214.contains(&offset) && is_off && value == 1 => {}
            SEMSTAT => {
                return Err(Refused::Undefined("a write of SEMSTAT, which can only be read"));
            }
            STATUS => self.status &= !value,
            DEF => self.def = value as u8,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    pub fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match (task, self.semaphore) {
            (ACQUIRE, Semaphore::Free | Semaphore::Cpu) => {
                self.semaphore = Semaphore::Cpu;
                io.event(ACQUIRED);
            }
            (ACQUIRE, _) => self.semaphore = Semaphore::CpuPending,
            (RELEASE, Semaphore::Cpu) => {
                self.semaphore = Semaphore::Free;
                self.released = io.bus.cycle + START;
            }
            // "Triggering the RELEASE task when the semaphore is not granted to
            // the CPU will have no effect."
            (RELEASE, _) => {}
            _ => return Err(Refused::Undefined("a task of another interface than the SPIS")),
        }
        Ok(())
    }
}

impl Serial {
    /// The pins of the SPIS. It only drives MISO while it is selected.
    pub fn spis_pins(&self) -> Vec<(usize, Use)> {
        [SCK, MISO, MOSI, CSN]
            .into_iter()
            .filter_map(|signal| Some((self.pin(signal)?, Use::Input)))
            .collect()
    }

    /// Refuse pins with which there cannot be a transaction.
    pub fn spis_check(&self, bus: &BusCx) -> Result<(), Refused> {
        for signal in [CSN, SCK] {
            if self.input(signal, bus).is_none() || !self.is_input_connected(signal, bus) {
                return Err(Refused::Undefined("an SPIS without the inputs CSN and SCK"));
            }
        }
        if self.pin(MOSI).is_some() && !self.is_input_connected(MOSI, bus) {
            return Err(Refused::Undefined("an SPIS's MOSI without its input buffer"));
        }
        Ok(())
    }
}

type SerialCx = Cx<Block<Serial>>;

fn state<T>(cx: &SerialCx, of: impl FnOnce(&mut Spis) -> T) -> T {
    cx.regs(|block| of(&mut block.model.spis))
}

/// The lines that the master drives.
#[derive(Clone, Copy)]
struct Lines {
    csn: (NetId, InputId),
    sck: (NetId, InputId),
    mosi: Option<(NetId, InputId)>,
}

fn is_high(cx: &SerialCx, line: (NetId, InputId), what: &'static str) -> bool {
    cx.access(|_, bus| input_read(bus, line, what)) != Level::Low
}

/// Wait until CSN goes low, and take part in the transaction.
pub(crate) async fn step(cx: &SerialCx) {
    let lines = cx.access(|block, bus| {
        let serial = &block.model;
        let [csn, sck, mosi] = [CSN, SCK, MOSI].map(|signal| serial.input(signal, bus));
        csn.zip(sck).map(|(csn, sck)| Lines { csn, sck, mosi })
    });
    let lines = lines.expect("they were checked");
    let now = cx.now();
    if is_high(cx, lines.csn, "an SPIS's CSN") {
        state(cx, |spis| _ = spis.deselected.get_or_insert(now));
    } else if let Some(since) = state(cx, |spis| spis.deselected.take()) {
        if now - since < DESELECT {
            cx.access(|_, bus| {
                bus.report(Finding::pulse_duration(lines.csn.0, bus.time(), "tSPIS,CWH, CSN high"));
            });
        }
        state(cx, |spis| spis.is_selected = true);
        transact(cx, lines).await;
        state(cx, |spis| spis.is_selected = false);
        return;
    }
    first([cx.changed(lines.csn.0), cx.written()]).await;
}

/// The buffers of a transaction that is granted.
#[derive(Clone, Copy)]
struct Granted {
    tx: Buffer,
    rx: Buffer,
}

/// Grant the transaction that begins, or not.
fn grant(cx: &SerialCx) -> Option<Granted> {
    let mut granted = None;
    act(cx, |serial, io| {
        if serial.spis.semaphore != Semaphore::Free {
            return Ok(());
        }
        if io.bus.cycle < serial.spis.released {
            return Err(Refused::Undefined("CSN that goes low within 0.125 µs of RELEASE"));
        }
        let (rx, tx) = (serial.rxd.buffer(serial.ram)?, serial.txd.buffer(serial.ram)?);
        if rx.size != 0 && serial.input(MOSI, io.bus).is_none() {
            return Err(Refused::Undefined("an SPIS that receives without a pin for MOSI"));
        }
        serial.spis.semaphore = Semaphore::Slave;
        granted = Some(Granted { tx, rx });
        Ok(())
    });
    granted
}

/// Drive MISO as `bit` says a moment later.
async fn output(cx: &SerialCx, bit: bool) {
    cx.clocks(OUTPUT).await;
    cx.access(|block, bus| {
        if let Some(pin) = block.model.pin(MISO) {
            pin_output(bus, pin, bit);
        }
    });
}

/// Take part in a transaction, until CSN is high.
async fn transact(cx: &SerialCx, lines: Lines) {
    let mut granted = grant(cx);
    let config = cx.regs(|block| block.model.config);
    let order = |byte: u8| if config & LSB_FIRST != 0 { byte.reverse_bits() } else { byte };
    let (idle, phase) = (config & CPOL != 0, config & CPHA != 0);
    let selected = cx.now();
    let mut sck = is_high(cx, lines.sck, "an SPIS's SCK");
    let (mut bits, mut count, mut clocked) = (0, 0, false);
    let mut out = order(next_byte(cx, granted.as_ref()).await);
    output(cx, out & 0x80 != 0).await;
    while !is_high(cx, lines.csn, "an SPIS's CSN") {
        let level = is_high(cx, lines.sck, "an SPIS's SCK");
        if level == sck {
            first([cx.changed(lines.csn.0), cx.changed(lines.sck.0)]).await;
            continue;
        }
        sck = level;
        if !clocked && cx.now() < selected + SELECT {
            cx.access(|_, bus| {
                let finding =
                    Finding::setup_time(lines.csn.0, bus.time(), "tSPIS,SUCSN, CSN to SCK");
                bus.report(finding);
            });
        }
        clocked = true;
        // The leading edge shifts if CPHA is 1, and the trailing one if not.
        if (level != idle) == phase {
            output(cx, out << count & 0x80 != 0).await;
            continue;
        }
        if count == 0 {
            byte_begin(cx, &mut granted);
        }
        let bit = lines.mosi.is_some_and(|mosi| is_high(cx, mosi, "an SPIS's MOSI"));
        bits = bits << 1 | u8::from(bit);
        count += 1;
        if count == 8 {
            count = 0;
            store(cx, granted.as_mut(), order(bits)).await;
            out = order(next_byte(cx, granted.as_ref()).await);
        }
    }
    cx.clocks(OUTPUT).await;
    end(cx, granted);
}

/// The next byte for the master: from the buffer, or ORC after its end, or DEF
/// if the transaction is ignored.
async fn next_byte(cx: &SerialCx, granted: Option<&Granted>) -> u8 {
    match granted {
        None => state(cx, |spis| spis.def),
        Some(Granted { tx, .. }) if tx.done == tx.size => cx.regs(|block| block.model.orc),
        Some(Granted { tx, .. }) => {
            let byte = cx.bus_read(tx.address + tx.done, Size::Byte).await;
            byte.expect("the buffer is in the RAM") as u8
        }
    }
}

/// The master clocks the first bit of a byte.
fn byte_begin(cx: &SerialCx, granted: &mut Option<Granted>) {
    let Some(Granted { tx, .. }) = granted else { return };
    if tx.done == tx.size {
        state(cx, |spis| spis.status |= OVERREAD);
    } else {
        tx.done += 1;
    }
}

/// Put `byte` into the buffer, if it has room.
async fn store(cx: &SerialCx, granted: Option<&mut Granted>, byte: u8) {
    let Some(Granted { rx, .. }) = granted else { return };
    if rx.done == rx.size {
        state(cx, |spis| spis.status |= OVERFLOW);
        return;
    }
    let stored = cx.bus_write(rx.address + rx.done, Size::Byte, byte.into()).await;
    stored.expect("the buffer is in the RAM");
    rx.done += 1;
    if rx.done == rx.size {
        act(cx, |_, io| {
            io.event(ENDRX);
            Ok(())
        });
    }
}

/// End a transaction, and give the semaphore back if it was granted.
fn end(cx: &SerialCx, granted: Option<Granted>) {
    act(cx, |serial, io| {
        if serial.mode == Mode::Spis
            && let Some(pin) = serial.pin(MISO)
        {
            pin_float(io.bus, pin);
        }
        let Some(Granted { tx, rx }) = granted else { return Ok(()) };
        (serial.txd.amount, serial.rxd.amount) = (tx.done, rx.done);
        let pending = serial.spis.semaphore == Semaphore::CpuPending;
        serial.spis.semaphore = if pending { Semaphore::Cpu } else { Semaphore::Free };
        serial.spis.released = io.bus.cycle;
        io.event(END);
        if pending {
            io.event(ACQUIRED);
        }
        Ok(())
    });
}
