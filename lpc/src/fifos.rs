//! The FIFOs of a Flexcomm interface, which its functions but the I2C have.
//!
//! UM11126 rev 2.8 gives their registers with each function, and all alike:
//! section 33.6.10 on for the USART, and section 34.6.9 on for the SPI. What an
//! entry is differs, so FIFOWR is the function's.
//!
//! With DMATX and DMARX a FIFO requests a transfer of the DMA for as long as it
//! is not full, or not empty. The DMA reads and writes an entry in as many bits
//! as the program has it use.
//!
//! A fault: the wake-ups for the DMA, a read of an empty receive FIFO, an entry
//! for a FIFO that is not enabled, and turning one off that is not empty.

use std::collections::VecDeque;

use microsim_core::peripheral::{BusCx, Size};

use crate::bus::{Modelled, Refused};

const FIFOCFG: u32 = 0xE00;
const FIFOSTAT: u32 = 0xE04;
const FIFOTRIG: u32 = 0xE08;
const FIFOINTENSET: u32 = 0xE10;
const FIFOINTENCLR: u32 = 0xE14;
const FIFOINTSTAT: u32 = 0xE18;
pub(crate) const FIFOWR: u32 = 0xE20;
pub(crate) const FIFORD: u32 = 0xE30;
const FIFORDNOPOP: u32 = 0xE40;
const FIFOSIZE: u32 = 0xE48;

/// FIFOCFG (tables 641 and 662).
const ENABLETX: u32 = 1 << 0;
const ENABLERX: u32 = 1 << 1;
/// SIZE, which only reads.
const SIZE_AT: u32 = 4;
const EMPTYTX: u32 = 1 << 16;
const EMPTYRX: u32 = 1 << 17;
const DMATX: u32 = 1 << 12;
const DMARX: u32 = 1 << 13;
const FIFOCFG_BITS: u32 = ENABLETX | ENABLERX | 3 << SIZE_AT | DMATX | DMARX | EMPTYTX | EMPTYRX;
const FIFOCFG_UNMODELLED: [(u32, &str); 1] =
    [(3 << 14, "the wake-ups of a Flexcomm interface for the DMA (WAKETX, WAKERX)")];

/// FIFOSTAT (tables 642 and 663), and the errors also in FIFOINTENSET,
/// FIFOINTENCLR and FIFOINTSTAT.
const TXERR: u32 = 1 << 0;
const RXERR: u32 = 1 << 1;
const PERINT: u32 = 1 << 3;
const TXEMPTY: u32 = 1 << 4;
const TXNOTFULL: u32 = 1 << 5;
const RXNOTEMPTY: u32 = 1 << 6;
const RXFULL: u32 = 1 << 7;
const TXLVL_AT: u32 = 8;
const RXLVL_AT: u32 = 16;

/// FIFOTRIG (tables 643 and 664): TXLVLENA and RXLVLENA, and the levels where
/// FIFOSTAT has them.
const TXLVLENA: u32 = 1 << 0;
const RXLVLENA: u32 = 1 << 1;
const LEVEL: u32 = 0xF;
const FIFOTRIG_BITS: u32 = TXLVLENA | RXLVLENA | LEVEL << TXLVL_AT | LEVEL << RXLVL_AT;

/// The interrupts of FIFOINTSTAT besides the errors (tables 646 and 667).
const TXLVL_INT: u32 = 1 << 2;
const RXLVL_INT: u32 = 1 << 3;
const PERINT_INT: u32 = 1 << 4;
const INTERRUPTS: u32 = TXERR | RXERR | TXLVL_INT | RXLVL_INT;

/// The registers of FIFOs with `depth` entries, whose SIZE is `size`.
pub(crate) const fn registers(depth: usize, size: u32) -> [Modelled; 10] {
    [
        Modelled { name: "FIFOCFG", offset: FIFOCFG, reset: Some(size << SIZE_AT) },
        Modelled { name: "FIFOSTAT", offset: FIFOSTAT, reset: Some(TXEMPTY | TXNOTFULL) },
        Modelled { name: "FIFOTRIG", offset: FIFOTRIG, reset: Some(0) },
        Modelled { name: "FIFOINTENSET", offset: FIFOINTENSET, reset: Some(0) },
        Modelled { name: "FIFOINTENCLR", offset: FIFOINTENCLR, reset: Some(0) },
        Modelled { name: "FIFOINTSTAT", offset: FIFOINTSTAT, reset: Some(0) },
        Modelled { name: "FIFOWR", offset: FIFOWR, reset: None },
        Modelled { name: "FIFORD", offset: FIFORD, reset: None },
        Modelled { name: "FIFORDNOPOP", offset: FIFORDNOPOP, reset: None },
        Modelled { name: "FIFOSIZE", offset: FIFOSIZE, reset: Some(depth as u32) },
    ]
}

/// The two FIFOs, of which the one to transmit has entries of `T`. Those of the
/// other are as FIFORD has them.
#[derive(Clone)]
pub(crate) struct Fifos<T> {
    depth: usize,
    /// SIZE of FIFOCFG.
    size: u32,
    /// ENABLETX, ENABLERX, DMATX and DMARX of FIFOCFG.
    config: u32,
    trigger: u32,
    /// FIFOINTENSET.
    interrupts: u32,
    /// TXERR and RXERR of FIFOSTAT.
    errors: u32,
    pub tx: VecDeque<T>,
    rx: VecDeque<u32>,
}

impl<T> Fifos<T> {
    /// FIFOs of `depth` entries, whose SIZE is `size`, as after reset.
    pub fn new(depth: usize, size: u32) -> Fifos<T> {
        let (tx, rx) = (VecDeque::new(), VecDeque::new());
        Fifos { depth, size, config: 0, trigger: 0, interrupts: 0, errors: 0, tx, rx }
    }

    /// Whether what is received can go somewhere.
    pub fn receives(&self) -> bool {
        self.config & ENABLERX != 0
    }

    pub fn is_rx_full(&self) -> bool {
        self.rx.len() == self.depth
    }

    /// Put `entry` in the transmit FIFO. "This could be an overflow caused by
    /// pushing data into a full FIFO" (table 642) sets TXERR.
    pub fn send(&mut self, entry: T) -> Result<(), Refused> {
        if self.config & ENABLETX == 0 {
            return Err(Refused::Unmodelled(
                "data for a transmit FIFO that is not enabled (ENABLETX)",
            ));
        }
        if self.tx.len() == self.depth {
            self.errors |= TXERR;
        } else {
            self.tx.push_back(entry);
        }
        Ok(())
    }

    /// Note that the transmit FIFO had nothing when it was needed: "an
    /// underflow if the FIFO is empty when data is needed" (table 663).
    pub fn underrun(&mut self) {
        self.errors |= TXERR;
    }

    /// Put `entry` in the receive FIFO, or set RXERR if that is full.
    pub fn received(&mut self, entry: u32) -> Result<(), &'static str> {
        if !self.receives() {
            return Err("data for a receive FIFO that is not enabled (ENABLERX)");
        }
        if self.is_rx_full() {
            self.errors |= RXERR;
        } else {
            self.rx.push_back(entry);
        }
        Ok(())
    }

    /// Whether the FIFOs request a transfer of the DMA from the receive FIFO,
    /// and one to the transmit FIFO: "if the FIFO is not empty", and "if the
    /// FIFO is not full" (table 641).
    pub fn dma_requests(&self) -> (bool, bool) {
        let on = |bits: u32| self.config & bits == bits;
        let receives = on(ENABLERX | DMARX) && !self.rx.is_empty();
        (receives, on(ENABLETX | DMATX) && self.tx.len() < self.depth)
    }

    /// Whether DMATX is set.
    pub fn is_dma_filled(&self) -> bool {
        self.config & DMATX != 0
    }

    /// Read less than a word, which only FIFORD takes: the lowest bits of an
    /// entry.
    pub fn narrow_read(&mut self, offset: u32, size: Size, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            FIFORD => Ok(self.read(FIFORD, false, cx)? & narrow_mask(size)),
            _ => Err(Refused::Unmodelled("a read of less than a word")),
        }
    }

    /// FIFOSTAT, with the function requesting an interrupt by `own`.
    fn status(&self, own: bool) -> u32 {
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        self.errors
            | flag(own, PERINT)
            | flag(self.tx.is_empty(), TXEMPTY)
            | flag(self.tx.len() < self.depth, TXNOTFULL)
            | flag(!self.rx.is_empty(), RXNOTEMPTY)
            | flag(self.is_rx_full(), RXFULL)
            | (self.tx.len() as u32) << TXLVL_AT
            | (self.rx.len() as u32) << RXLVL_AT
    }

    /// FIFOINTSTAT, the interrupts that the FIFOs request, and the function by
    /// `own`.
    pub fn pending(&self, own: bool) -> u32 {
        let level = |at: u32| (self.trigger >> at & LEVEL) as usize;
        let mut pending = self.errors;
        // "0 = generate an interrupt when the TX FIFO becomes empty."
        if self.trigger & TXLVLENA != 0 && self.tx.len() <= level(TXLVL_AT) {
            pending |= TXLVL_INT;
        }
        // "0 = generate an interrupt when the RX FIFO has one entry."
        if self.trigger & RXLVLENA != 0 && self.rx.len() > level(RXLVL_AT) {
            pending |= RXLVL_INT;
        }
        pending & self.interrupts | if own { PERINT_INT } else { 0 }
    }

    /// Read the register at `offset`, with the function requesting an interrupt
    /// by `own`.
    pub fn read(&mut self, offset: u32, own: bool, cx: &mut BusCx) -> Result<u32, Refused> {
        const EMPTY: Refused =
            Refused::Unmodelled("a read of the receive FIFO of a Flexcomm interface with no data");
        match offset {
            FIFOCFG => Ok(self.config | self.size << SIZE_AT),
            FIFOSTAT => Ok(self.status(own)),
            FIFOTRIG => Ok(self.trigger),
            // "The complete set of interrupt enables may also be read from this
            // register as well as FIFOINTENSET" (sections 33.6.14 and 34.6.13).
            FIFOINTENSET | FIFOINTENCLR => Ok(self.interrupts),
            FIFOINTSTAT => Ok(self.pending(own)),
            FIFORD => {
                // The function may wait for the space.
                cx.wake();
                self.rx.pop_front().ok_or(EMPTY)
            }
            FIFORDNOPOP => self.rx.front().copied().ok_or(EMPTY),
            FIFOSIZE => Ok(self.depth as u32),
            FIFOWR => Err(Refused::Unmodelled("a read of a register that is only written")),
            _ => Err(Refused::NoModel),
        }
    }

    /// Write the register at `offset`, but for FIFOWR.
    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        match offset {
            FIFOCFG => {
                check(value, FIFOCFG_BITS, &FIFOCFG_UNMODELLED)?;
                return self.configure(value);
            }
            FIFOSTAT => self.errors &= !(value & (TXERR | RXERR)),
            FIFOTRIG => {
                check(value, FIFOTRIG_BITS, &[])?;
                self.trigger = value;
            }
            FIFOINTENSET => {
                check(value, INTERRUPTS, &[])?;
                self.interrupts |= value;
            }
            FIFOINTENCLR => {
                check(value, INTERRUPTS, &[])?;
                self.interrupts &= !value;
            }
            FIFOINTSTAT | FIFORD | FIFORDNOPOP | FIFOSIZE => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// Have FIFOCFG be `value`.
    fn configure(&mut self, value: u32) -> Result<(), Refused> {
        if value & EMPTYTX != 0 {
            self.tx.clear();
        }
        if value & EMPTYRX != 0 {
            self.rx.clear();
        }
        let off = |bit: u32| self.config & !value & bit != 0;
        if off(ENABLETX) && !self.tx.is_empty() || off(ENABLERX) && !self.rx.is_empty() {
            return Err(Refused::Unmodelled(
                "turning a FIFO of a Flexcomm interface off that is not empty",
            ));
        }
        self.config = value & (ENABLETX | ENABLERX | DMATX | DMARX);
        Ok(())
    }
}

/// The bits of an access of `size`.
pub(crate) fn narrow_mask(size: Size) -> u32 {
    !0 >> (32 - 8 * size.bytes())
}

/// Refuse a `value` with reserved bits, which are not in `bits`, or with those
/// of `unmodelled`.
pub(crate) fn check(
    value: u32,
    bits: u32,
    unmodelled: &[(u32, &'static str)],
) -> Result<(), Refused> {
    if let Some((_, what)) = unmodelled.iter().find(|(bits, _)| value & bits != 0) {
        return Err(Refused::Unmodelled(what));
    }
    if value & !bits != 0 {
        return Err(Refused::Unmodelled("setting a reserved bit"));
    }
    Ok(())
}
