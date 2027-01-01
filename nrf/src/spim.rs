//! SPIM, the SPI masters with EasyDMA.
//!
//! 4413_417 v1.11 section 6.25. SPIM3 has more than the others: two higher
//! rates, a chip select CSN, a D/CX line that tells commands from data, and a
//! delay with which MISO is read.
//!
//! # Timing
//!
//! STARTED comes with START, as PTR and MAXCNT are taken over then. On an
//! nRF52840-QIAA-D it came an eighth of a microsecond later. The transaction
//! starts 1 µs after START, or [`START_3`] on SPIM3: CSN is asserted then, and
//! CSNDUR later the first bit starts. The bytes
//! follow each other without a gap, and [`crate::spi`] has how each is sent.
//! CSNDUR after the last bit CSN is released, and the transaction ends. ENDTX
//! and ENDRX come with the end of the last byte of each buffer, and with the
//! start of the first one for a buffer without any. All of these were within an
//! eighth of a microsecond on that chip.
//!
//! # The registers of SPIM3 on the others
//!
//! Section 6.25.6 has them as "Not supported" there. nrfx's driver for the SPIM
//! writes RXDELAY, CSNDUR, CSNPOL and PSELDCX on each. They read as 0 and
//! ignore writes, as all of them but CSNPOL were seen to on SPIM0 of that chip.
//!
//! # Errata
//!
//! Of 4413_679 v1.4, these of SPIM3:
//!
//! - 174: ENDRX and ENDTX have their connections to the PPI swapped, as here.
//! - 193: SUSPEND in the last byte makes it stop working. That is a fault here.
//! - 195: it goes on drawing current once disabled, until firmware writes 1 to
//!   an address without a register. That write is let through.
//! - 198: it can send wrong data if the CPU uses the same slave of the RAM as
//!   the buffer is in. Nothing says which, and it does not happen here. The
//!   workaround of nrfx's driver is in [`crate::clock_power`].
//!
//! # What is a fault
//!
//! What the document does not define: a START before END or STOPPED, a SUSPEND
//! without a transaction, a buffer outside the RAM, and receiving without a pin
//! for MISO. STALLSTAT has no model. A RESUME without a SUSPEND does nothing,
//! as on that chip after the end of a suspended transaction.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Size};

use crate::easydma::Buffer;
use crate::interface::{Block, Io, Refused, Short};
use crate::pads::{Use, pin_output};
use crate::serial::{Mode, Serial, act};
use crate::spi::{Line, MISO, START};

const TASK_START: u32 = 0x010;
const TASK_STOP: u32 = 0x014;
const TASK_SUSPEND: u32 = 0x01C;
const TASK_RESUME: u32 = 0x020;
const STOPPED: u32 = 0x104;
pub(crate) const ENDRX: u32 = 0x110;
const END: u32 = 0x118;
pub(crate) const ENDTX: u32 = 0x120;
const STARTED: u32 = 0x14C;
/// What the workaround for erratum 195 writes 1 to.
const ERRATUM_195: u32 = 0x004;
const RXDELAY: u32 = 0x560;
const CSNDUR: u32 = 0x564;
const CSNPOL: u32 = 0x568;
const PSELDCX: u32 = 0x56C;
const DCXCNT: u32 = 0x570;

pub(crate) const END_START: Short = (17, END, TASK_START);

/// The number of CSN's PSEL register.
const CSN: usize = 3;

/// The time from START to CSN on SPIM3, in cycles. The document has 1 µs for
/// every SPIM. An nRF52840-QIAA-D asserted CSN 0.44 µs earlier than that, and
/// END came as much earlier.
pub(crate) const START_3: u64 = 36;

/// DCXCNT: "Value 0xF indicates that all bytes are command bytes."
const ALL_COMMANDS: u32 = 0xF;

/// A transaction.
#[derive(Clone, Copy)]
struct Transaction {
    tx: Buffer,
    rx: Buffer,
    /// The cycle at which CSN is asserted.
    start: u64,
}

impl Transaction {
    /// "When the maximum number of bytes in the receive buffer is larger than
    /// the number of bytes in the transmit buffer, the contents of register ORC
    /// will be transmitted".
    fn length(&self) -> u32 {
        self.tx.size.max(self.rx.size)
    }
}

#[derive(Clone)]
pub(crate) struct Spim {
    /// It is SPIM3.
    pub is_full: bool,
    rxdelay: u32,
    csndur: u32,
    csnpol: bool,
    pseldcx: u32,
    dcxcnt: u32,
    transaction: Option<Transaction>,
    /// The last byte is being sent.
    is_last: bool,
    is_suspended: bool,
    /// STOP was triggered, and STOPPED has not come.
    stopping: bool,
    /// The cycle at which CSN was released last.
    released: u64,
}

impl Spim {
    /// One that is SPIM3 if `is_full`.
    pub fn new(is_full: bool) -> Spim {
        Spim {
            is_full,
            rxdelay: 2,
            csndur: 2,
            csnpol: false,
            pseldcx: u32::MAX,
            dcxcnt: 0,
            transaction: None,
            is_last: false,
            is_suspended: false,
            stopping: false,
            released: 0,
        }
    }

    pub fn is_busy(&self) -> bool {
        self.transaction.is_some() || self.stopping
    }

    /// Read a register that only SPIM3 has.
    pub fn read(&self, offset: u32) -> Result<u32, Refused> {
        Ok(match offset {
            RXDELAY..=PSELDCX if !self.is_full => 0,
            _ if !self.is_full => return Err(Refused::NoModel),
            RXDELAY => self.rxdelay,
            CSNDUR => self.csndur,
            CSNPOL => self.csnpol.into(),
            PSELDCX => self.pseldcx,
            DCXCNT => self.dcxcnt,
            _ => return Err(Refused::NoModel),
        })
    }
}

impl Serial {
    /// The pins that only SPIM3 has.
    pub fn spim_pins(&self) -> Vec<(usize, Use)> {
        if !self.spim.is_full {
            return Vec::new();
        }
        let csn = self.pin(CSN).map(|pin| (pin, Use::Output(!self.spim.csnpol)));
        let dcx = Serial::pin_of(self.spim.pseldcx).map(|pin| (pin, Use::Output(true)));
        csn.into_iter().chain(dcx).collect()
    }

    /// Whether `offset` has a register of SPIM3 that the others ignore.
    pub fn spim_ignores(offset: u32) -> bool {
        (RXDELAY..=PSELDCX).contains(&offset)
    }

    /// Write a register that only SPIM3 has, on SPIM3.
    pub fn spim_write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if offset == ERRATUM_195 && value == 1 && self.mode == Mode::Off {
            return Ok(());
        }
        self.idle_check()?;
        let limit = match offset {
            RXDELAY => 7,
            CSNDUR => 0xFF,
            CSNPOL => 1,
            DCXCNT => 0xF,
            _ => u32::MAX,
        };
        if value > limit {
            return Err(Refused::Undefined("a value that the SPIM's register does not have"));
        }
        match offset {
            RXDELAY => self.spim.rxdelay = value,
            CSNDUR => self.spim.csndur = value,
            CSNPOL => {
                self.spim.csnpol = value == 1;
                self.chip_select(false, bus);
            }
            PSELDCX if self.mode != Mode::Off => {
                return Err(Refused::Undefined("a write of the PSELDCX of an enabled SPIM"));
            }
            PSELDCX => self.spim.pseldcx = value,
            DCXCNT => self.spim.dcxcnt = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// Assert CSN, or release it.
    fn chip_select(&self, assert: bool, bus: &mut BusCx) {
        if self.mode == Mode::Spim
            && self.spim.is_full
            && let Some(pin) = self.pin(CSN)
        {
            pin_output(bus, pin, assert == self.spim.csnpol);
        }
    }

    pub fn spim_task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        let spim = &self.spim;
        match task {
            TASK_START if spim.transaction.is_some() || spim.stopping => {
                return Err(Refused::Undefined("START before the last transaction's END"));
            }
            TASK_START => {
                let (rx, tx) = (self.rxd.buffer(self.ram)?, self.txd.buffer(self.ram)?);
                self.line(0, io.bus)?;
                if rx.size != 0 && self.input(MISO, io.bus).is_none() {
                    return Err(Refused::Undefined("an SPIM that receives without a pin for MISO"));
                }
                // "If END-START shortcut is used, minimum duration CSN will
                // stay high between transactions."
                let released = self.spim.released + u64::from(self.spim.csndur);
                let lead = if self.spim.is_full { START_3 } else { START };
                let start = released.max(io.bus.cycle + lead);
                self.spim.transaction = Some(Transaction { tx, rx, start });
                io.event(STARTED);
            }
            TASK_STOP => self.spim.stopping = true,
            TASK_SUSPEND if spim.transaction.is_none() => {
                return Err(Refused::Undefined("SUSPEND without a transaction"));
            }
            TASK_SUSPEND if spim.is_full && spim.is_last => {
                return Err(Refused::Undefined(
                    "SUSPEND in the last byte of SPIM3, which halts it (erratum 193)",
                ));
            }
            TASK_SUSPEND => self.spim.is_suspended = true,

            TASK_RESUME => self.spim.is_suspended = false,
            _ => return Err(Refused::Undefined("a task of another interface than the SPIM")),
        }
        Ok(())
    }
}

type SerialCx = Cx<Block<Serial>>;

/// Do a transaction, or stop, if one of them is due.
pub(crate) async fn step(cx: &SerialCx) {
    let (transaction, stops) =
        cx.regs(|block| (block.model.spim.transaction, block.model.spim.stopping));
    if let Some(transaction) = transaction {
        cx.until(transaction.start).await;
        transact(cx, transaction).await;
    } else if stops {
        // "The STOPPED event is generated even if the STOP task is triggered
        // while there is no ongoing transaction."
        act(cx, |serial, io| {
            serial.spim.stopping = false;
            io.event(STOPPED);
            Ok(())
        });
    } else {
        cx.written().await;
    }
}

async fn transact(cx: &SerialCx, transaction: Transaction) {
    let length = transaction.length();
    let mut line = None;
    act(cx, |serial, io| {
        let delay = if serial.spim.is_full { serial.spim.rxdelay } else { 0 };
        line = Some(serial.line(delay.into(), io.bus)?);
        serial.chip_select(true, io.bus);
        Ok(())
    });
    let Some(mut line) = line else { return };
    let mut progress = Progress { transaction, ended_rx: false, ended_tx: false };
    select_wait(cx).await;
    progress.events(cx, false);
    for byte in 0..length {
        line_hold(cx, &line).await;
        let stops = cx.regs(|block| {
            let spim = &mut block.model.spim;
            spim.is_last = byte + 1 == length;
            spim.stopping
        });
        if stops {
            break;
        }
        let data = progress.next(cx).await;
        command_or_data(cx, byte);
        line.byte_send(cx, data, byte < transaction.rx.size).await;
        progress.store(cx, &mut line).await;
    }
    line.rest(cx);
    line.finish(cx).await;
    progress.store(cx, &mut line).await;
    select_wait(cx).await;
    progress.events(cx, true);
    act(cx, |serial, io| {
        serial.chip_select(false, io.bus);
        let spim = &mut serial.spim;
        (spim.transaction, spim.is_last, spim.is_suspended) = (None, false, false);
        spim.released = io.bus.cycle;
        // "The END event will be generated after both the ENDRX and ENDTX
        // events have been generated."
        io.event(END);
        Ok(())
    });
}

/// Let the time pass that there is between an edge of CSN and one of SCK.
async fn select_wait(cx: &SerialCx) {
    let wait = cx.regs(|block| {
        let spim = &block.model.spim;
        if spim.is_full { spim.csndur } else { 0 }
    });
    cx.clocks(wait.into()).await;
}

/// Wait while the transaction is suspended.
async fn line_hold(cx: &SerialCx, line: &Line) {
    while cx.regs(|block| block.model.spim.is_suspended && !block.model.spim.stopping) {
        line.rest(cx);
        cx.written().await;
    }
}

/// Drive D/CX for the byte with the number `byte`.
fn command_or_data(cx: &SerialCx, byte: u32) {
    cx.access(|block, bus| {
        let spim = &block.model.spim;
        if spim.is_full
            && let Some(pin) = Serial::pin_of(spim.pseldcx)
        {
            let is_command = spim.dcxcnt == ALL_COMMANDS || byte < spim.dcxcnt;
            pin_output(bus, pin, !is_command);
        }
    });
}

/// How far a transaction is.
struct Progress {
    transaction: Transaction,
    ended_rx: bool,
    ended_tx: bool,
}

impl Progress {
    /// The next byte to send.
    async fn next(&mut self, cx: &SerialCx) -> u8 {
        let tx = &mut self.transaction.tx;
        if tx.taken == tx.size {
            return cx.regs(|block| block.model.orc);
        }
        let byte = cx.bus_read(tx.address + tx.taken, Size::Byte).await;
        tx.taken += 1;
        byte.expect("the buffer is in the RAM") as u8
    }

    /// The byte from [`Progress::next`] has been sent. Store what has come, of
    /// which "the additional received bytes will be discarded".
    async fn store(&mut self, cx: &SerialCx, line: &mut Line) {
        self.transaction.tx.done = self.transaction.tx.taken;
        while let Some(byte) = line.received.pop_front() {
            let rx = &mut self.transaction.rx;
            if rx.done < rx.size {
                let stored = cx.bus_write(rx.address + rx.done, Size::Byte, byte.into()).await;
                stored.expect("the buffer is in the RAM");
                rx.done += 1;
            }
        }
        self.events(cx, false);
    }

    /// Generate ENDTX and ENDRX if the buffers have ended, or in any case if
    /// the transaction has `ended`: "If the ENDTX event has not already been
    /// generated when the SPI master has come to a stop, the ENDTX event will
    /// be generated even if all bytes in the buffer have not been transmitted."
    fn events(&mut self, cx: &SerialCx, ended: bool) {
        let Transaction { tx, rx, .. } = self.transaction;
        let ends_tx = !self.ended_tx && (ended || tx.done == tx.size);
        let ends_rx = !self.ended_rx && (ended || rx.done == rx.size);
        self.ended_tx |= ends_tx;
        self.ended_rx |= ends_rx;
        act(cx, |serial, io| {
            if ends_tx {
                serial.txd.amount = tx.done;
                io.event(ENDTX);
            }
            if ends_rx {
                serial.rxd.amount = rx.done;
                io.event(ENDRX);
            }
            Ok(())
        });
    }
}
