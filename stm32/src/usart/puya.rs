//! What Puya's LPUART has beyond the model of the others: PY32F032 Reference
//! Manual (Chinese) V0.3 ("RM") chapter 29.
//!
//! The pins (section 29.4.2): TXINV and RXINV invert the levels of TX and RX,
//! SWAP exchanges their pins, and DATAINV inverts the data bits and the parity
//! bit. MSBFIRST has the most significant bit of the word follow the start bit.
//! With PCE it is a fault, as the manual does not say where the parity bit goes
//! then.
//!
//! Half-duplex mode (section 29.2.10): with HDSEL, the receiver listens to the
//! pin of TX, and the transmitter drives the pin only during a frame. So the
//! receiver hears what the transmitter sends, unless RE is clear. The line
//! needs a pull-up: a start bit on one that floated is a finding, and no frame.
//!
//! The manual contradicts itself on TXOE_ALWAYS_ON, whose reset value is 0 in
//! one place and 1 in another, so it is a fault.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time};
use microsim_core::{Finding, PeripheralFault};

use super::{PCE, Regs, STOP, UE};

// LPUART_CR2.
pub const SWAP: u32 = 1 << 15;
pub const RXINV: u32 = 1 << 16;
pub const TXINV: u32 = 1 << 17;
pub const DATAINV: u32 = 1 << 18;
pub const MSBFIRST: u32 = 1 << 19;
const TXOE_ALWAYS_ON: u32 = 1 << 20;
const CR2_MODELLED: u32 = STOP | SWAP | RXINV | TXINV | DATAINV | MSBFIRST;

// LPUART_CR3.
pub const HDSEL: u32 = 1 << 3;
/// The bits that Puya's LPUART_CR3 has beyond the others that the model
/// supports, all of which change only while UE is clear.
pub(super) const CR3_PUYA: u32 = HDSEL;

fn unmodelled(what: &'static str) -> PeripheralFault {
    PeripheralFault::Unmodelled { what }
}

/// The pins.
impl Regs {
    /// The pin that the receiver listens to.
    pub(super) fn rx_pin(&self) -> NetId {
        match self.pins.across {
            Some((_, tx_in)) if self.cr3 & HDSEL != 0 => tx_in,
            _ => self.pins.rx,
        }
    }

    /// What the receiver makes of a level of its pin.
    pub(super) fn received_level(&self, level: Level) -> Level {
        match level {
            Level::High if self.cr2 & RXINV != 0 => Level::Low,
            Level::Low if self.cr2 & RXINV != 0 => Level::High,
            level => level,
        }
    }

    /// What drives TX's pin for a bit.
    pub(super) fn tx_drive(&self, high: bool) -> Drive {
        if high == (self.cr2 & TXINV == 0) { Drive::High } else { Drive::Low }
    }

    /// What drives TX's pin while the transmitter is on and sends no frame.
    pub(super) fn tx_at_rest(&self) -> Drive {
        if self.cr3 & HDSEL != 0 { Drive::HighZ } else { self.tx_drive(true) }
    }

    /// The bits of a word as the line has them, the first one lowest, from
    /// those of LPUART_TDR, or the other way round for LPUART_RDR.
    pub(super) fn in_line_order(&self, word: u16) -> u16 {
        let bits = self.data_bits();
        let word = if self.cr2 & DATAINV != 0 { !word & ((1 << bits) - 1) } else { word };
        if self.cr2 & MSBFIRST != 0 { word.reverse_bits() >> (16 - bits) } else { word }
    }

    /// The finding of a half-duplex line that went to the level of a start bit
    /// from one that nobody knows: whether that starts a frame depends on luck.
    pub(super) fn unclear_start(
        &mut self,
        nets: &Nets,
        clock: &Clock,
        now: u64,
    ) -> Option<Finding<()>> {
        if self.cr3 & HDSEL == 0 || !self.receiver_on() {
            return None;
        }
        let pin = self.rx_pin();
        let last = nets.changes_in(pin, ..=clock.time_of_edge(now)).next_back()?;
        let edge = clock.edge_at_or_after(last.time + Time::from_ps(1));
        if self.received_level(last.to) != Level::Low || edge < self.search_from {
            return None;
        }
        let finding = Finding::unclear_input(last.from, pin, last.time, "a USART receiver")?;
        self.search_from = edge + 1;
        Some(finding)
    }
}

/// The registers.
impl Regs {
    /// Write LPUART_CR2.
    pub(super) fn puya_cr2_write(
        &mut self,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & TXOE_ALWAYS_ON != 0 {
            return Err(unmodelled("LPUART TXOE_ALWAYS_ON"));
        }
        if value & !CR2_MODELLED != 0 {
            return Err(unmodelled("a reserved bit of LPUART_CR2"));
        }
        self.stop_check(value)?;
        self.while_disabled(self.cr2, value, "changing LPUART_CR2 while UE is set")?;
        let old = std::mem::replace(&mut self.cr2, value);
        if let Some((rx_out, tx_in)) = &mut self.pins.across
            && (old ^ value) & SWAP != 0
        {
            // UE is clear, so neither pin is driven.
            cx.drive(self.pins.tx, Drive::HighZ);
            std::mem::swap(&mut self.pins.tx, rx_out);
            std::mem::swap(&mut self.pins.rx, tx_in);
        }
        Ok(())
    }

    /// Check that UE may be set with LPUART_CR1 at `cr1`.
    pub(super) fn puya_enable_check(&self, cr1: u32) -> Result<(), PeripheralFault> {
        if cr1 & UE != 0 && cr1 & PCE != 0 && self.cr2 & MSBFIRST != 0 {
            return Err(unmodelled("an LPUART's MSBFIRST with PCE set"));
        }
        Ok(())
    }
}
