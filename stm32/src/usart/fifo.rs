//! The FIFOs of a USART or an LPUART, and the flags that follow what waits in
//! them, or without them in USART_TDR and USART_RDR.

use microsim_core::PeripheralFault;

use super::{
    CR3_FIFO, FIFOEN, Flag, LEVELS, RXFF, RXFT, RXFTCFG, RXNE, Regs, TXE, TXFE, TXFT, TXFTCFG, UE,
};

/// The words that each FIFO holds (RM0490 rev 6 table 124, RM0444 rev 6 table
/// 195 and RM0456 rev 7 table 674). A received one more is in USART_RDR.
const FIFO_SIZE: usize = 8;

/// A word that was received, with the errors of its frame.
#[derive(Clone, Copy, Debug)]
pub struct Received {
    pub word: u16,
    pub noise: bool,
    pub frame_error: bool,
    pub parity_error: bool,
}

impl Received {
    pub fn is_erroneous(self) -> bool {
        self.noise || self.frame_error || self.parity_error
    }
}

/// The words that a value of TXFTCFG or RXFTCFG stands for: 1/8, 1/4, 1/2, 3/4,
/// 7/8 and all of a FIFO's depth (RM0490 rev 6 section 26.8.4).
fn threshold(cfg: u32) -> Option<usize> {
    [1, 2, 4, 6, 7, 8].get(cfg as usize).copied()
}

impl Regs {
    fn fifos_on(&self) -> bool {
        self.cr1 & FIFOEN != 0
    }

    /// The written words that can wait for the shift register.
    fn tx_capacity(&self) -> usize {
        if self.fifos_on() { FIFO_SIZE } else { 1 }
    }

    /// The received words that can wait to be read.
    pub(super) fn rx_capacity(&self) -> usize {
        if self.fifos_on() { FIFO_SIZE + 1 } else { 1 }
    }

    /// Whether as many words wait as the RXFIFO holds without USART_RDR, which
    /// has no clock in Stop mode.
    pub(super) fn fills_in_stop(&self) -> bool {
        self.fifos_on() && self.rx.len() == FIFO_SIZE
    }

    /// The flags among [`LEVELS`] that are set.
    pub(super) fn levels_now(&self) -> u32 {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        let (sent, received) = (self.tx.len(), self.rx.len());
        let flags = bit(sent < self.tx_capacity(), TXE) | bit(received > 0, RXNE);
        if !self.fifos_on() {
            return flags;
        }
        let reaches = |words: usize, cfg: u32| threshold(cfg).is_some_and(|least| words >= least);
        let empties = reaches(FIFO_SIZE - sent, (self.cr3 & TXFTCFG) >> 29);
        flags
            | bit(sent == 0 && !self.txfe_cleared, TXFE)
            | bit(empties && self.cr1 & UE != 0, TXFT)
            | bit(reaches(received, (self.cr3 & RXFTCFG) >> 25), RXFT)
            | bit(received == self.rx_capacity(), RXFF)
    }

    /// Note at `cycle` which of [`LEVELS`] have been set since the last look.
    pub(super) fn levels_raise(&mut self, cycle: u64) {
        let levels = self.levels_now();
        let raised = levels & !std::mem::replace(&mut self.levels, levels);
        debug_assert_eq!(raised & !LEVELS, 0);
        let flags = [
            (TXE, Flag::Txe),
            (RXNE, Flag::Rxne),
            (TXFE, Flag::Txfe),
            (RXFF, Flag::Rxff),
            (RXFT, Flag::Rxft),
            (TXFT, Flag::Txft),
        ];
        for (_, flag) in flags.into_iter().filter(|(bit, _)| raised & bit != 0) {
            self.raise(flag, cycle);
        }
    }

    /// Check the bits of `value`, written to USART_CR3, that are for the FIFOs.
    ///
    /// They may be set without FIFOEN, as ST's HAL sets the thresholds, and do
    /// nothing then.
    pub(super) fn cr3_fifo_check(&self, value: u32) -> Result<(), PeripheralFault> {
        if !self.has_fifos() && value & CR3_FIFO != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "a reserved bit of USART_CR3 (this instance has no FIFOs)",
            });
        }
        let cfgs = [(value & TXFTCFG) >> 29, (value & RXFTCFG) >> 25];
        if cfgs.into_iter().any(|cfg| threshold(cfg).is_none()) {
            return Err(PeripheralFault::Unmodelled {
                what: "a reserved threshold of a USART's FIFO (TXFTCFG, RXFTCFG)",
            });
        }
        let old = self.cr3 & (TXFTCFG | RXFTCFG);
        let new = value & (TXFTCFG | RXFTCFG);
        self.while_disabled(old, new, "changing USART_CR3's TXFTCFG or RXFTCFG while UE is set")
    }
}
