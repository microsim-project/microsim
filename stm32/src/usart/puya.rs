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
//! Break characters (section 29.2.4.3): SBKRQ sets SBKF, and after the frame
//! that is being sent, a bit time of low for each bit of a frame with one stop
//! bit goes out, and then two of high (section 29.2.3). They clear SBKF. Data
//! that waits comes after it. SBKRQ with CTSE is a fault, as the break may or
//! may not wait for CTS.
//!
//! Mute mode (section 29.2.8): while RWU is set, frames set no flags. MMRQ sets
//! it. With WAKE clear, an idle frame clears it, without setting IDLE, and MMRQ
//! does nothing on a line that has been idle for a frame since the last one.
//! With WAKE set, a word whose most significant bit is 1 is an address, in its
//! low four bits, or in all the others with ADDM7 (RM0444 rev 6 section
//! 34.4.9). The one in ADD clears RWU, and is received as any other word, with
//! CMF. Another sets RWU. The MSB is the parity bit with PCE, which is a fault.
//!
//! Character match (section 29.4.2, ADD): otherwise a word that is ADD sets CMF
//! outside mute mode. The manual does not say what is compared of a word of
//! nine bits or with a parity bit, so CMIE is a fault with either.
//!
//! IDLE is set as an idle frame ends on a line that is high as the receiver is
//! enabled too, "not only after a frame" (section 29.2.8.1).
//!
//! Driver enable (section 29.2.12.3): with DEM, the pin of RTS has DE, which is
//! active, high or low by DEP, from 1 + DEAT × P kernel cycles before the first
//! start bit until 1 + DEDT × P after the last stop bit, where P is
//! LPUART_BRR's bits 20 to 11, or 1 if they are 0. Data written after that stop
//! bit waits until DE is inactive, and then for DEAT again (section 29.4.1).
//! The model has TC set at the end of the last stop bit, and no DE for the idle
//! frame of enabling the transmitter. DEM with RTSE or CTSE is a fault, as the
//! manual does not say what they do together.
//!
//! Reception (section 29.4.3): with OVRDIS a word overwrites the one that
//! waits, without ORE. With DMAR and DDRE a word with an error sets RXNE too,
//! and the DMA is not asked for a word until PE, FE and NE are clear.
//!
//! Wake-up (section 29.2.13): with UESM, WUF is set by the event that WUS
//! selects, in Stop mode or not. That is an address as in mute mode, with its
//! MSB set, the end of a start bit, or RXNE. With WUFIE it requests the
//! interrupt, which wakes the chip. RXNE does so with RXNEIE, whatever WUS is.
//! The model has UESM stay set after a wake-up, for firmware to clear.
//!
//! Stop mode in mute mode needs WAKE set and an address as the event, and RXNE
//! clear (section 29.2.13.2). It is a fault otherwise.
//!
//! The manual contradicts itself on TXOE_ALWAYS_ON, whose reset value is 0 in
//! one place and 1 in another, so it is a fault.
// TODO: measure on hardware: whether BUSY is set in mute mode (the model: no,
// as "no reception status bit is set"), what CMF does with a word of nine bits
// or a parity bit, and with an address, whether a break clears TC, when DE
// rises with an idle frame, when TC is set with DEDT, and
// whether hardware clears UESM ("the bit is cleared after the wake-up").

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time};
use microsim_core::{Finding, PeripheralFault};

use super::{CTSE, Cx, Flag, M0, PCE, RTSE, RXNE, Regs, STOP, Samples, UE, Variant, WAKE, sending};

// LPUART_CR1.
pub const MME: u32 = 1 << 13;
pub const CMIE: u32 = 1 << 14;
pub const DEDT: u32 = 0x1F << 16;
pub const DEAT: u32 = 0x1F << 21;
/// The bits that Puya's LPUART_CR1 has beyond the others that the model
/// supports.
pub(super) const CR1_PUYA: u32 = MME | CMIE | DEDT | DEAT;

// LPUART_CR2.
pub const SWAP: u32 = 1 << 15;
pub const RXINV: u32 = 1 << 16;
pub const TXINV: u32 = 1 << 17;
pub const DATAINV: u32 = 1 << 18;
pub const MSBFIRST: u32 = 1 << 19;
pub const ADDM7: u32 = 1 << 4;
pub const ADD: u32 = 0xFF << 24;
const TXOE_ALWAYS_ON: u32 = 1 << 20;
const CR2_MODELLED: u32 = STOP | SWAP | RXINV | TXINV | DATAINV | MSBFIRST | ADDM7 | ADD;

// LPUART_CR3.
pub const HDSEL: u32 = 1 << 3;
pub const OVRDIS: u32 = 1 << 12;
pub const DDRE: u32 = 1 << 13;
pub const DEM: u32 = 1 << 14;
pub const DEP: u32 = 1 << 15;
pub const WUS: u32 = 0b11 << 20;
pub const WUS_ADDRESS: u32 = 0b00 << 20;
pub(super) const WUS_RESERVED: u32 = 0b01 << 20;
pub const WUS_START: u32 = 0b10 << 20;
pub const WUS_RXNE: u32 = 0b11 << 20;
pub const WUFIE: u32 = 1 << 22;
/// The bits that Puya's LPUART_CR3 has beyond the others that the model
/// supports. Only WUFIE changes while UE is set.
pub(super) const CR3_PUYA: u32 = HDSEL | OVRDIS | DDRE | DEM | DEP | WUS | WUFIE;

// LPUART_RQR.
pub const SBKRQ: u32 = 1 << 1;
pub const MMRQ: u32 = 1 << 2;

// LPUART_ISR. CMCF and WUCF in LPUART_ICR are in the places of CMF and WUF.
pub const CMF: u32 = 1 << 17;
pub const SBKF: u32 = 1 << 18;
pub const RWU: u32 = 1 << 19;
pub const WUF: u32 = 1 << 20;

/// What the modes add to the registers.
#[derive(Clone, Copy, Debug, Default)]
pub struct Modes {
    /// A break is due or is being sent.
    pub(super) sbkf: bool,
    /// The receiver is in mute mode.
    pub(super) rwu: bool,
    pub(super) cmf: bool,
    pub(super) wuf: bool,
    /// The cycle from which on the line's high level counts for an idle frame,
    /// until one has been received.
    pub(super) quiet_from: Option<u64>,
    /// An idle frame was the last that was received.
    is_idle: bool,
    /// DE is active.
    pub(super) is_driving: bool,
}

impl Modes {
    /// Their flags in LPUART_ISR.
    pub(super) fn flags(self) -> u32 {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        bit(self.wuf, WUF) | bit(self.cmf, CMF) | bit(self.sbkf, SBKF) | bit(self.rwu, RWU)
    }

    /// Clear the flags that `icr`, written to LPUART_ICR, has.
    pub(super) fn clear(&mut self, icr: u32) {
        self.cmf &= icr & CMF == 0;
        self.wuf &= icr & WUF == 0;
    }

    /// The receiver is enabled at `cycle`.
    pub(super) fn receiver_starts(&mut self, cycle: u64) {
        (self.quiet_from, self.is_idle) = (Some(cycle), false);
    }

    /// A start bit has come.
    pub(super) fn line_begins(&mut self) {
        (self.quiet_from, self.is_idle) = (None, false);
    }
}

/// Send a break character, in the transmitter's epoch `epoch`.
pub(super) async fn break_send(cx: &Cx<Regs>, epoch: u64, sent_bits: &mut u64) -> Option<()> {
    let (tx, timing) = cx.regs(|regs| {
        regs.tx_busy = true;
        (regs.pins.tx, regs.bit_timing())
    });
    cx.drive(tx, cx.regs(|regs| regs.tx_drive(false)));
    sending(cx, epoch, timing.advance(sent_bits, timing.data_bits + 2)).await?;
    cx.drive(tx, cx.regs(|regs| regs.tx_drive(true)));
    sending(cx, epoch, timing.advance(sent_bits, 2)).await?;
    cx.regs(|regs| regs.modes.sbkf = false);
    Some(())
}

/// Make DE active, if it is not, and wait until the start bit may follow.
pub(super) async fn driver_enable(cx: &Cx<Regs>, epoch: u64) -> Option<()> {
    if cx.regs(|regs| regs.cr3 & DEM == 0 || regs.modes.is_driving) {
        return Some(());
    }
    let cycles = cx.access(|regs, bus| {
        (regs.tx_busy, regs.modes.is_driving) = (true, true);
        regs.drive_requests(bus);
        regs.driver_enable_time(DEAT)
    });
    sending(cx, epoch, cycles).await
}

/// Make DE inactive, after its time.
pub(super) async fn driver_disable(cx: &Cx<Regs>, epoch: u64) -> Option<()> {
    let cycles = cx.regs(|regs| regs.driver_enable_time(DEDT));
    sending(cx, epoch, cycles).await?;
    cx.access(|regs, bus| {
        regs.modes.is_driving = false;
        regs.drive_requests(bus);
    });
    Some(())
}

/// Wait for `end`, where the start bit that came ends, and set WUF, if that is
/// what wakes the chip.
pub(super) async fn start_wakes(cx: &Cx<Regs>, end: u64) {
    if cx.regs(|regs| regs.is_wake_event(WUS_START)) {
        cx.until(end).await;
        let now = cx.now();
        cx.access(|regs, bus| {
            regs.wake_event(WUS_START, now);
            regs.drive_requests(bus);
        });
    }
}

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

    /// What DE's pin is driven with, with DEM.
    pub(super) fn driver_enable_level(&self) -> Drive {
        let is_active_high = self.cr3 & DEP == 0;
        match (self.cr1 & UE != 0, self.modes.is_driving == is_active_high) {
            (false, _) => Drive::HighZ,
            (true, true) => Drive::High,
            (true, false) => Drive::Low,
        }
    }

    /// The cycles that DE is active before or after what is sent, by `field`,
    /// DEAT or DEDT (section 29.2.12.3).
    fn driver_enable_time(&self, field: u32) -> u64 {
        let count = u64::from((self.cr1 & field) >> field.trailing_zeros());
        (1 + count * u64::from(self.brr >> 11).max(1)) * self.apb_divider
    }

    /// Whether an error keeps the DMA from being asked to read LPUART_RDR.
    pub(super) fn is_dma_masked(&self) -> bool {
        self.cr3 & DDRE != 0 && (self.pe || self.fe || self.ne)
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

/// What the transmitter and the receiver do.
impl Regs {
    /// The transmitter is about to do something else than sending data, at
    /// `cycle`, which sets TC if a data frame was `sent` and no data waits.
    /// Returns whether TC is still to be set.
    pub(super) fn data_sent(&mut self, sent: bool, cycle: u64) -> bool {
        if sent && self.tx.is_empty() {
            self.tc = true;
            self.raise(Flag::Tc, cycle);
            return false;
        }
        sent
    }

    /// Set IDLE, or leave mute mode, if the line has been high for a frame. If
    /// it has not yet, but is high, returns the cycle at which it will have
    /// been.
    pub(super) fn idle_due(&mut self, nets: &Nets, clock: &Clock, now: u64) -> Option<u64> {
        let from = self.modes.quiet_from.filter(|_| self.receiver_on() && !self.is_asleep)?;
        let (rx, time) = (self.rx_pin(), clock.time_of_edge(now));
        if self.received_level(nets.level_at(rx, time)) != Level::High {
            return None;
        }
        let rose = nets.changes_in(rx, ..=time).next_back();
        let rose = rose.map_or(0, |change| clock.edge_at_or_after(change.time));
        let samples = Samples {
            first: from.max(rose),
            timing: self.bit_timing(),
            low_power: self.variant == Variant::LowPower,
        };
        let due = samples.delivery();
        if now < due {
            return Some(due);
        }
        (self.modes.quiet_from, self.modes.is_idle) = (None, true);
        if !self.modes.rwu {
            self.idle_line(now);
        } else if self.cr1 & WAKE == 0 {
            self.modes.rwu = false;
        }
        None
    }

    /// Whether `word` is an address, and then whether it is the one in ADD.
    fn address_matches(&self, word: u16) -> Option<bool> {
        let bits = self.data_bits();
        let width = if self.cr2 & ADDM7 != 0 { bits - 1 } else { 4 };
        let mask = (1 << width) - 1;
        let is_address = word >> (bits - 1) & 1 != 0;
        is_address.then(|| (u32::from(word) ^ self.cr2 >> 24) & mask == 0)
    }

    /// Whether `event`, a value of WUS, sets WUF.
    fn is_wake_event(&self, event: u32) -> bool {
        self.puya.is_some() && self.works_in_stop() && self.cr3 & WUS == event
    }

    /// `event`, a value of WUS, happens at `cycle`.
    pub(super) fn wake_event(&mut self, event: u32, cycle: u64) {
        if self.is_wake_event(event) && self.receiver_on() {
            self.modes.wuf = true;
            self.raise(Flag::Wuf, cycle);
        }
    }

    /// Why the LPUART cannot go into Stop mode with UESM, if mute mode or the
    /// address that wakes the chip keeps it from it.
    pub(super) fn stop_in_mute_mode(&self) -> Option<&'static str> {
        let by_address = self.cr3 & WUS == WUS_ADDRESS;
        if self.modes.rwu && !(self.cr1 & WAKE != 0 && by_address) {
            Some("Stop mode with an LPUART's UESM set in mute mode, but by addresses (WAKE, WUS)")
        } else if self.modes.rwu && self.levels_now() & RXNE != 0 {
            Some("Stop mode with an LPUART's UESM set in mute mode and RXNE set")
        } else if self.cr3 & WUFIE != 0 && by_address && self.cr1 & PCE != 0 {
            Some("Stop mode until an LPUART's address (WUS) with PCE set")
        } else {
            None
        }
    }

    /// See to mute mode and character match for `word`, received at `cycle`.
    /// Returns whether the receiver takes it.
    pub(super) fn word_taken(&mut self, word: u16, cycle: u64) -> bool {
        if self.address_matches(word) == Some(true) {
            self.wake_event(WUS_ADDRESS, cycle);
        }
        let matches = if self.cr1 & (MME | WAKE) == MME | WAKE {
            let address = self.address_matches(word);
            if let Some(matches) = address {
                self.modes.rwu = !matches;
            }
            address == Some(true)
        } else {
            u32::from(word) == self.cr2 >> 24
        };
        if matches && !self.modes.rwu {
            self.modes.cmf = true;
            self.raise(Flag::Cmf, cycle);
        }
        !self.modes.rwu
    }
}

/// The registers.
impl Regs {
    /// Write LPUART_RQR.
    pub(super) fn puya_request(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let (breaks, mutes) = (value & SBKRQ != 0, value & MMRQ != 0);
        let has_word = self.levels_now() & RXNE != 0;
        for (is_so, what) in [
            (value & !(SBKRQ | MMRQ) != 0, "a reserved bit of LPUART_RQR"),
            (breaks && !self.transmitter_on(), "an LPUART break (SBKRQ) with its transmitter off"),
            (breaks && self.cr3 & CTSE != 0, "an LPUART break (SBKRQ) with CTSE set"),
            (mutes && self.cr1 & MME == 0, "LPUART mute mode (MMRQ) with MME clear"),
            (mutes && !self.receiver_on(), "LPUART mute mode (MMRQ) with its receiver off"),
            (mutes && has_word, "LPUART mute mode (MMRQ) with RXNE set"),
        ] {
            if is_so {
                return Err(unmodelled(what));
            }
        }
        self.modes.sbkf |= breaks;
        self.modes.rwu |= mutes && (self.cr1 & WAKE != 0 || !self.modes.is_idle);
        Ok(())
    }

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
        if self.receiver_on() && (self.cr2 ^ value) & ADD != 0 {
            return Err(unmodelled("changing LPUART_CR2's ADD while UE and RE are set"));
        }
        let others = [self.cr2, value].map(|cr2| cr2 & !ADD);
        let what = "changing LPUART_CR2, but for ADD, while UE is set";
        self.while_disabled(others[0], others[1], what)?;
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
        if self.puya.is_none() || cr1 & UE == 0 {
            return Ok(());
        }
        let has_parity = cr1 & PCE != 0;
        let is_addressed = cr1 & (MME | WAKE) == MME | WAKE;
        let flow = self.cr3 & (RTSE | CTSE) != 0;
        for (is_so, what) in [
            (self.cr3 & DEM != 0 && flow, "LPUART driver enable (DEM) with RTSE or CTSE set"),
            (has_parity && self.cr2 & MSBFIRST != 0, "an LPUART's MSBFIRST with PCE set"),
            (
                has_parity && is_addressed,
                "LPUART mute mode until an address (MME and WAKE) with PCE set",
            ),
            (
                cr1 & CMIE != 0 && !is_addressed && (has_parity || cr1 & M0 != 0),
                "LPUART character match (CMIE) with PCE or M0 set",
            ),
        ] {
            if is_so {
                return Err(unmodelled(what));
            }
        }
        let locked = WAKE | DEAT | DEDT;
        self.while_disabled(
            self.cr1 & locked,
            cr1 & locked,
            "changing LPUART_CR1's WAKE, DEAT or DEDT while UE is set",
        )
    }
}
