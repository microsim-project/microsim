//! A channel: its registers, its FIFO, and where its transfer is.

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Level, NetId};

use super::{
    BNDT, BRC, BRDDEC, BREQ, BRSDEC, DBX, DDEC, DHX, DINC, DREQ, DTEF, DTEIE, EN, FIFOL, HTF, HTIE,
    IDLEF, LA, PACK, PAM, SBX, SDEC, SINC, SUSP, SUSPF, SUSPIE, SWREQ, TCF, TCIE, TOF, TOIE,
    TRIGPOL, TRIGSEL, UB1, ULEF, ULEIE, UPDATES, USEF, USEIE,
};
use crate::exti::{Seen, Source};

/// The registers that a linked-list item holds, in the order of its data
/// structure, with the bit of CxLLR that says that it has each (RM0456 rev 7
/// figure 56).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Linked {
    Tr1,
    Tr2,
    Br1,
    Sar,
    Dar,
    Tr3,
    Br2,
    Llr,
}

impl Linked {
    pub const ALL: [(Linked, u32); 8] = [
        (Linked::Tr1, 1 << 31),
        (Linked::Tr2, 1 << 30),
        (Linked::Br1, UB1),
        (Linked::Sar, 1 << 28),
        (Linked::Dar, 1 << 27),
        (Linked::Tr3, 1 << 26),
        (Linked::Br2, 1 << 25),
        (Linked::Llr, 1 << 16),
    ];

    /// Its bit in [`Channel::stale`].
    pub fn bit(self) -> u8 {
        1 << self as u8
    }
}

/// What a port does for a channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// It reads from the source.
    Source,
    /// It writes to the destination.
    Destination,
    /// It reads a register of the next linked-list item.
    Link,
}

/// What a channel is doing.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum Phase {
    #[default]
    Idle,
    /// It moves the data of its linked-list item.
    Data,
    /// It loads the next one.
    Link(Link),
}

/// The loading of a linked-list item.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Link {
    /// What is still to read, from where.
    pub registers: VecDeque<Linked>,
    pub addr: u32,
    /// Whether its first read, which a trigger may condition, was made.
    pub begun: bool,
    /// CxTR2's TRIGM and TCEM and CxLLR of the item before.
    pub conditioned: Conditioned,
    pub mode: u32,
    pub llr: u32,
}

/// The events of a trigger, as a channel takes them (figure 69).
#[derive(Clone, Debug)]
pub struct Trigger {
    source: Source,
    /// What it has seen of that, and up to when.
    seen: Seen,
    until: Time,
    /// The level that its edge goes to.
    to: Level,
    /// A hit lets the transfer that it conditions go on.
    pub fired: bool,
    /// Another hit waits for that transfer to end.
    memorised: bool,
}

impl Trigger {
    /// Watch `source` from now on, for falling edges or for rising ones. A pin
    /// at an unclear level is a finding.
    pub fn new(source: Source, falling: bool, cx: &mut BusCx) -> Self {
        let to = if falling { Level::Low } else { Level::High };
        let until = cx.time();
        let (_, seen) = Seen::changes(None, cx.nets, source, until, until);
        let trigger = Trigger { source, seen, until, to, fired: false, memorised: false };
        trigger.level_check(source.level_at(cx.nets, until), until, cx);
        trigger
    }

    pub fn net(&self) -> NetId {
        self.source.net()
    }

    /// Whether it watches `source` for falling edges, or for rising ones.
    pub fn watches(&self, source: Source, falling: bool) -> bool {
        self.net() == source.net() && (self.to == Level::Low) == falling
    }

    fn level_check(&self, level: Level, time: Time, cx: &mut BusCx) {
        if matches!(self.source, Source::Pin(_))
            && let Some(finding) = Finding::unclear_input(level, self.net(), time, "a DMA trigger")
        {
            cx.report(finding);
        }
    }

    /// Take the edges up to now, and say whether there was one, and whether one
    /// was lost.
    fn follow(&mut self, cx: &mut BusCx) -> (bool, bool) {
        let to = self.to;
        let now = cx.time();
        let (changes, seen) = Seen::changes(Some(self.seen), cx.nets, self.source, self.until, now);
        (self.seen, self.until) = (seen, now);
        for change in &changes {
            self.level_check(change.to, change.time, cx);
        }
        let changed = !changes.is_empty();
        let changes = changes.into_iter();
        let edges = changes.filter(|change| change.to == to && change.from.bit().is_some());
        let mut lost = false;
        for _ in 0..edges.count() {
            if self.fired {
                lost |= self.memorised;
                self.memorised = true;
            } else {
                self.fired = true;
            }
        }
        (changed, lost)
    }

    /// The transfer that it conditions is over.
    pub fn spend(&mut self) {
        self.fired = std::mem::take(&mut self.memorised);
    }
}

/// CxTR2's TRIGM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Conditioned {
    Block,
    RepeatedBlock,
    Link,
    Burst,
}

/// The bytes of a beat, between the port and the FIFO.
#[derive(Clone, Copy, Debug)]
pub struct Arriving {
    pub at: u64,
    bytes: [u8; 4],
    len: usize,
}

#[derive(Clone, Debug, Default)]
pub struct Channel {
    /// Whether it has 2D addressing, and so CxTR3, CxBR2 and BRC.
    pub two_d: bool,
    /// Half of the bytes of its FIFO, or 0 for a channel of the LPDMA, which
    /// has none.
    pub half: u32,
    pub lbar: u32,
    /// CxCR, with EN and SUSP.
    pub cr: u32,
    pub tr1: u32,
    pub tr2: u32,
    /// CxBR1 as programmed, and its BNDT and BRC as they count down.
    pub br1: u32,
    pub bndt: u32,
    pub brc: u32,
    pub sar: u32,
    pub dar: u32,
    pub tr3: u32,
    pub br2: u32,
    pub llr: u32,
    /// The flags of CxSR but IDLEF, and the cycle at which each last rose, by
    /// bit.
    flags: u32,
    raised_at: [u64; 16],
    pub phase: Phase,
    /// The bytes of the block's source that the destination has.
    out: u32,
    /// The beats left in the programmed burst that each side is in, or 0
    /// between bursts.
    source_burst: u32,
    destination_burst: u32,
    /// Whether the block, and the item, have begun to read.
    block_begun: bool,
    pub item_begun: bool,
    /// What is on its way to the destination, after SBX and a truncation.
    pub fifo: VecDeque<u8>,
    pub arriving: VecDeque<Arriving>,
    /// How much of the FIFO its port was granted to write.
    leaving: u32,
    /// The request that it serves, by index, or none with SWREQ.
    pub line: Option<usize>,
    pub trigger: Option<Trigger>,
    /// The cycle from which it takes its peripheral's next request.
    pub request_from: u64,
    /// SUSP has taken effect.
    pub suspended: bool,
    /// The registers to write before it is enabled again, by
    /// [`Linked::bit`].
    pub stale: u8,
    /// A data transfer error waits for a RESET.
    pub broken: bool,
}

impl Channel {
    pub fn new(two_d: bool, half: u32) -> Self {
        Channel { two_d, half, ..Channel::default() }
    }

    pub fn enabled(&self) -> bool {
        self.cr & EN != 0
    }

    pub fn priority(&self) -> u32 {
        self.cr >> 22 & 0b11
    }

    pub fn software(&self) -> bool {
        self.tr2 & SWREQ != 0
    }

    /// Whether its peripheral is the destination.
    pub fn to_peripheral(&self) -> bool {
        !self.software() && self.tr2 & DREQ != 0
    }

    /// CxTR2's TCEM.
    pub fn mode(&self) -> u32 {
        self.tr2 >> 30
    }

    pub fn conditioned(&self) -> Conditioned {
        match self.tr2 >> 14 & 0b11 {
            0b01 if self.two_d => Conditioned::RepeatedBlock,
            0b00 | 0b01 => Conditioned::Block,
            0b10 => Conditioned::Link,
            _ => Conditioned::Burst,
        }
    }

    // ---- the data ----

    /// SDW_LOG2 and DDW_LOG2 in bytes, which are 1, 2 or 4 once checked.
    pub fn source_width(&self) -> u32 {
        1 << (self.tr1 & 0b11)
    }

    pub fn destination_width(&self) -> u32 {
        1 << (self.tr1 >> 16 & 0b11)
    }

    /// Whether the bytes go through as they come, packed or unpacked where the
    /// widths differ.
    pub fn streams(&self) -> bool {
        self.source_width() == self.destination_width() || self.tr1 & PACK != 0
    }

    /// The bytes of the FIFO that a beat from the source takes, and that one to
    /// the destination does.
    // TODO: measure on hardware what the FIFO holds where data are padded or
    // truncated (the model: the narrower of the two).
    fn footprints(&self) -> (u32, u32) {
        let (source, destination) = (self.source_width(), self.destination_width());
        let narrower = source.min(destination);
        if self.streams() { (source, destination) } else { (narrower, narrower) }
    }

    /// The bytes of the source that a beat to the destination carries.
    fn carried(&self) -> u32 {
        if self.streams() { self.destination_width() } else { self.source_width() }
    }

    /// BNDT as programmed.
    fn block(&self) -> u32 {
        self.br1 & BNDT
    }

    fn level(&self) -> u32 {
        self.fifo.len() as u32
    }

    /// The beats that one access of the port moves at most: section 17.4.10,
    /// up to half of the FIFO, and 16, without crossing 1 Kbyte.
    fn at_most(&self, beats: u32, width: u32, moves: Option<u32>) -> u32 {
        let boundary = moves.map_or(u32::MAX, |addr| (1024 - addr % 1024) / width);
        beats.min((self.half / width).max(1)).min(16).min(boundary)
    }

    /// The beats that the source port would move next, and those that it would
    /// if the FIFO had room.
    ///
    /// Section 17.4.10: "when FIFO level ≤ 2^dma_fifo_size[x] - (SBL_1[5:0]+1)
    /// * 2^SDW_LOG2[1:0]", where the first is "half the FIFO size".
    fn source_beats(&self) -> Option<(u32, bool)> {
        if self.phase != Phase::Data || self.bndt == 0 {
            return None;
        }
        let width = self.source_width();
        let burst =
            if self.source_burst > 0 { self.source_burst } else { self.programmed_source() };
        let moves = (self.tr1 & SINC != 0).then_some(self.sar);
        let beats = self.at_most(burst.min(self.bndt / width), width, moves);
        if self.half == 0 {
            return Some((beats, self.fifo.is_empty() && self.arriving.is_empty()));
        }
        let bytes = beats * self.footprints().0;
        let arriving: u32 = self.arriving.iter().map(|beat| beat.len as u32).sum();
        // What a write was granted for is as good as gone. AN5593 rev 9 section
        // 2.6 has halves of the FIFO follow each other on both ports with "One
        // GPDMA dead clock cycle", so that one is read while another is
        // written.
        let level = self.level() - self.leaving;
        let fits = level + bytes <= self.half && self.level() + arriving + bytes <= 2 * self.half;
        Some((beats, fits))
    }

    /// The beats that the destination port would move next, and whether the
    /// FIFO has them.
    fn destination_beats(&self) -> Option<(u32, bool)> {
        if self.phase != Phase::Data || self.out == self.block() {
            return None;
        }
        let left = (self.block() - self.out) / self.carried();
        let width = self.destination_width();
        let burst = if self.destination_burst > 0 {
            self.destination_burst
        } else {
            self.programmed_destination()
        };
        let moves = (self.tr1 & DINC != 0).then_some(self.dar);
        let beats = self.at_most(burst.min(left), width, moves);
        Some((beats, self.level() >= beats * self.footprints().1))
    }

    /// SBL_1 + 1 and DBL_1 + 1.
    fn programmed_source(&self) -> u32 {
        (self.tr1 >> 4 & 0x3F) + 1
    }

    fn programmed_destination(&self) -> u32 {
        (self.tr1 >> 20 & 0x3F) + 1
    }

    /// The beats that `side` can move now, as far as the FIFO goes, where
    /// `busy` says that the other side is under way.
    ///
    /// Where bursts of the two sides do not fit each other in the FIFO, so that
    /// both would wait for ever, the one that can moves fewer: "singles or
    /// bursts of a lower size".
    pub fn beats(&self, side: Side, busy: bool) -> Option<u32> {
        if side == Side::Link {
            return matches!(self.phase, Phase::Link(_)).then_some(1);
        }
        let source = self.source_beats();
        let destination = self.destination_beats();
        let (beats, fits) = if side == Side::Source { source? } else { destination? };
        if fits {
            return Some(beats);
        }
        let other = if side == Side::Source { destination } else { source };
        let settled = !busy && self.arriving.is_empty() && self.half != 0;
        if !settled || other.is_some_and(|(_, fits)| fits) {
            return None;
        }
        let (into, out_of) = self.footprints();
        let room = self.half.saturating_sub(self.level()) / into;
        let fewer = match side {
            Side::Source => room,
            _ if source.is_some() && room > 0 => 0,
            _ => self.level() / out_of,
        };
        (fewer > 0).then_some(fewer.min(beats))
    }

    /// Whether `side`'s next beat begins a programmed burst.
    pub fn at_burst(&self, side: Side) -> bool {
        match side {
            Side::Source => self.source_burst == 0,
            Side::Destination => self.destination_burst == 0,
            Side::Link => true,
        }
    }

    /// Whether the trigger holds up `side`: section 17.8.11, TRIGM.
    pub fn is_held(&self, side: Side) -> bool {
        let Some(trigger) = &self.trigger else { return false };
        if let Phase::Link(link) = &self.phase {
            return link.conditioned == Conditioned::Link && !link.begun && !trigger.fired;
        }
        let begins = match (self.conditioned(), side) {
            (Conditioned::Block, Side::Source) => !self.block_begun,
            (Conditioned::RepeatedBlock, Side::Source) => !self.item_begun,
            // "The first memory burst read of a (possibly 2D/repeated) block …
            // is gated by the occurrence of both the hardware request and one
            // trigger hit."
            (Conditioned::Burst, Side::Source) if self.to_peripheral() => !self.item_begun,
            (Conditioned::Burst, Side::Source) => self.at_burst(side),
            (Conditioned::Burst, Side::Destination) => self.to_peripheral() && self.at_burst(side),
            _ => false,
        };
        begins && !trigger.fired
    }

    /// Whether `side` waits for the peripheral's request as it begins its next
    /// beat.
    pub fn needs_request(&self, side: Side) -> bool {
        match side {
            _ if self.software() => false,
            // Section 17.8.11: with BREQ, the peripheral has a protocol "at a
            // block level".
            _ if self.tr2 & BREQ != 0 => side == Side::Source && !self.block_begun,
            // Section 18.4.11: a transfer of the LPDMA, a read and its write,
            // is "granted by the arbiter once", whichever is the peripheral.
            Side::Source if self.half == 0 => true,
            // Section 17.4.11: "the first memory read of a (possibly
            // 2D/repeated) block … is gated by the occurrence of the
            // corresponding and selected hardware request".
            Side::Source if self.to_peripheral() => !self.item_begun,
            Side::Source => self.at_burst(side),
            Side::Destination => self.half != 0 && self.to_peripheral() && self.at_burst(side),
            Side::Link => false,
        }
    }

    /// The transfer on `side` that starts is the one its peripheral requested,
    /// rather than the memory's.
    pub fn is_requested(&self, side: Side) -> bool {
        self.needs_request(side)
            && (self.half == 0 || self.to_peripheral() == (side == Side::Destination))
    }

    /// Take a beat `value` from the source, which the FIFO has at the end of
    /// cycle `at`.
    pub fn beat_take(&mut self, value: u32, at: u64) {
        let (width, kept) = (self.source_width(), self.footprints().0);
        let mut bytes = value.to_le_bytes();
        // Section 17.4.10: with SBX, "the two bytes of the unaligned half-word
        // at the middle of each source data word are exchanged".
        if self.tr1 & SBX != 0 && width == 4 {
            bytes.swap(1, 2);
        }
        // Table 141: PAM 00 is left-truncated, and 01 right-truncated.
        if kept < width && self.tr1 & PAM != 0 {
            bytes.rotate_left((width - kept) as usize);
        }
        self.arriving.push_back(Arriving { at, bytes, len: kept as usize });
        self.block_begun = true;
        self.item_begun = true;
        self.bndt -= width;
        if self.tr1 & SINC != 0 {
            self.sar = self.sar.wrapping_add(width);
        }
        if self.source_burst == 0 {
            self.source_burst = self.programmed_source();
        }
        self.source_burst -= 1;
        if self.source_burst == 0 {
            self.sar = offset(self.sar, self.tr3 & 0x1FFF, self.br1 & SDEC);
            if !self.to_peripheral() {
                self.spend(Conditioned::Burst);
            }
        } else if self.bndt == 0 {
            // Section 17.8.14: the last burst "is internally shorten to match
            // the block size. In this case, the additional
            // GPDMA_CxTR3.SAO[12:0] is not applied."
            self.source_burst = 0;
            if !self.to_peripheral() {
                self.spend(Conditioned::Burst);
            }
        }
    }

    /// Put the beats that have arrived by `cycle` in the FIFO.
    pub fn arrive(&mut self, cycle: u64) {
        while let Some(&beat) = self.arriving.front().filter(|beat| beat.at <= cycle) {
            self.fifo.extend(&beat.bytes[..beat.len]);
            self.arriving.pop_front();
        }
    }

    /// The destination port is granted for `beats`.
    pub fn write_grant(&mut self, beats: u32) {
        self.leaving = beats * self.footprints().1;
    }

    /// The next beat to the destination, off the FIFO.
    pub fn beat_give(&mut self) -> u32 {
        let len = self.footprints().1 as usize;
        self.leaving = self.leaving.saturating_sub(len as u32);
        let mut bytes = [0; 4];
        for (byte, stored) in bytes.iter_mut().zip(self.fifo.drain(..len)) {
            *byte = stored;
        }
        let width = self.destination_width() as usize;
        if len < width && self.tr1 & PAM != 0 && bytes[len - 1] & 0x80 != 0 {
            // PAM 01, sign extended.
            bytes[len..width].fill(0xFF);
        }
        if self.tr1 & DBX != 0 && width > 1 {
            bytes.swap(0, 1);
            bytes.swap(2, 3);
        }
        if self.tr1 & DHX != 0 && width == 4 {
            bytes.rotate_left(2);
        }
        u32::from_le_bytes(bytes)
    }

    /// The destination has taken a beat. Returns the bytes of the source that
    /// it had before.
    // TODO: measure on hardware whether DAO is applied after a last burst that
    // is shortened (the model: no, as the manual says of SAO).
    pub fn gave_beat(&mut self) -> u32 {
        let before = self.out;
        self.out += self.carried();
        if self.tr1 & DINC != 0 {
            self.dar = self.dar.wrapping_add(self.destination_width());
        }
        if self.destination_burst == 0 {
            self.destination_burst = self.programmed_destination();
        }
        self.destination_burst -= 1;
        let whole = self.destination_burst == 0;
        if whole {
            self.dar = offset(self.dar, self.tr3 >> 16 & 0x1FFF, self.br1 & DDEC);
        }
        if whole || self.out == self.block() {
            self.destination_burst = 0;
            if self.to_peripheral() {
                self.spend(Conditioned::Burst);
            }
        }
        before
    }

    /// Whether half of the block is at the destination, which had `before`.
    ///
    /// Section 17.7: "when half of the source block size bytes (rounded-up
    /// integer of GPDMA_CxBR1.BNDT[15:0] / 2) is transferred".
    pub fn reached_half(&self, before: u32) -> bool {
        let half = self.block().div_ceil(2);
        before < half && self.out >= half
    }

    /// Whether the destination has the whole block.
    pub fn is_block_done(&self) -> bool {
        self.phase == Phase::Data && self.out == self.block()
    }

    /// Whether HTF rises at half of a block: section 17.8.11, TCEM. An item is
    /// a block, or a repeated one, whose half is some blocks.
    pub fn half_is_of_block(&self) -> bool {
        match self.mode() {
            0b00 => true,
            0b01 => !self.two_d,
            0b10 => self.blocks() == 1,
            _ => self.blocks() == 1 && self.is_last(),
        }
    }

    /// The number of blocks after which HTF rises, if it is a number of them.
    ///
    /// Section 17.7: "when half of the repeated blocks (rounded-up integer of
    /// (GPDMA_CxBR1.BRC[10:0] + 1) / 2) is transferred".
    pub fn half_of_blocks(&self) -> Option<u32> {
        let counts = match self.mode() {
            0b00 => false,
            0b01 => self.two_d,
            0b10 => self.blocks() > 1,
            _ => self.blocks() > 1 && self.is_last(),
        };
        counts.then(|| self.blocks().div_ceil(2))
    }

    /// The blocks of the item, BRC + 1.
    pub fn blocks(&self) -> u32 {
        ((self.br1 & BRC) >> BRC.trailing_zeros()) + 1
    }

    /// Whether no item follows: section 17.8.18, CxLLR is 0.
    pub fn is_last(&self) -> bool {
        self.llr == 0
    }

    /// Begin a block of the item.
    pub fn block_start(&mut self) {
        self.out = 0;
        self.block_begun = false;
    }

    /// Move the addresses on after a block, by CxBR2.
    pub fn skip_after_block(&mut self) {
        self.sar = offset(self.sar, self.br2 & 0xFFFF, self.br1 & BRSDEC);
        self.dar = offset(self.dar, self.br2 >> 16, self.br1 & BRDDEC);
    }

    /// Give BNDT and BRC the values that were programmed.
    pub fn counts_restore(&mut self) {
        self.bndt = self.block();
        self.brc = (self.br1 & BRC) >> BRC.trailing_zeros();
    }

    /// How many items of the peripheral's width are left in the block, for the
    /// peripherals.
    pub fn left(&self) -> u32 {
        if self.to_peripheral() && self.half != 0 {
            (self.block() - self.out) / self.carried()
        } else {
            self.bndt / self.source_width()
        }
    }

    // ---- the trigger ----

    /// Take the trigger's changes up to now, and say whether there was one.
    pub fn trigger_follow(&mut self, cx: &mut BusCx) -> bool {
        let Some(trigger) = &mut self.trigger else { return false };
        let (changed, lost) = trigger.follow(cx);
        if lost {
            self.raise(TOF, cx.cycle);
        }
        changed
    }

    /// A transfer that `level` has a trigger condition is over.
    pub fn spend(&mut self, level: Conditioned) {
        if self.conditioned() == level
            && let Some(trigger) = &mut self.trigger
        {
            trigger.spend();
        }
    }

    /// Which trigger CxTR2 selects, and by which edge: section 17.8.11 has
    /// TRIGPOL 00 and 11 as none.
    pub fn selected_trigger(&self) -> Option<(u32, bool)> {
        let id = (self.tr2 & TRIGSEL) >> TRIGSEL.trailing_zeros();
        match (self.tr2 & TRIGPOL) >> TRIGPOL.trailing_zeros() {
            0b01 => Some((id, false)),
            0b10 => Some((id, true)),
            _ => None,
        }
    }

    // ---- the flags ----

    pub fn raise(&mut self, flag: u32, cycle: u64) {
        self.flags |= flag;
        self.raised_at[flag.trailing_zeros() as usize] = cycle;
    }

    pub fn flags_clear(&mut self, flags: u32) {
        self.flags &= !flags;
    }

    /// CxSR.
    pub fn sr(&self) -> u32 {
        let level = if self.half == 0 { 0 } else { self.level() / self.footprints().1 };
        let idle = if self.enabled() && !self.suspended { 0 } else { IDLEF };
        self.flags | level << FIFOL.trailing_zeros() | idle
    }

    /// CxBR1, as BNDT and BRC count.
    pub fn br1(&self) -> u32 {
        self.br1 & !(BNDT | BRC) | self.brc << BRC.trailing_zeros() | self.bndt
    }

    /// Whether an enabled flag has requested the interrupt by `cycle`: from
    /// the cycle after it rose.
    pub fn interrupt(&self, cycle: u64) -> bool {
        let enables = [
            (TCF, TCIE),
            (HTF, HTIE),
            (DTEF, DTEIE),
            (ULEF, ULEIE),
            (USEF, USEIE),
            (SUSPF, SUSPIE),
            (TOF, TOIE),
        ];
        enables.into_iter().any(|(flag, enable)| {
            self.flags & flag != 0
                && self.cr & enable != 0
                && self.raised_at[flag.trailing_zeros() as usize] < cycle
        })
    }

    /// Take a write of CxCR's RESET: section 17.8.9.
    ///
    /// "The reset is effective when the channel is in steady state", suspended
    /// or disabled.
    pub fn reset(&mut self) -> Result<(), &'static str> {
        if self.enabled() {
            if !self.suspended {
                return Err("RESET of a DMA channel that is neither suspended nor disabled");
            }
            // "the user must explicitly reconfigure the channel including the
            // hardware-modified configuration registers".
            self.stale |= Linked::Br1.bit() | Linked::Sar.bit() | Linked::Dar.bit();
        }
        self.disable();
        self.cr &= !SUSP;
        self.suspended = false;
        self.broken = false;
        self.fifo.clear();
        self.leaving = 0;
        (self.source_burst, self.destination_burst) = (0, 0);
        Ok(())
    }

    /// End the channel's transfer.
    pub fn disable(&mut self) {
        self.cr &= !EN;
        self.phase = Phase::Idle;
        self.trigger = None;
        self.line = None;
    }

    // ---- the settings ----

    /// Whether the settings are ones that section 17.4.16 has as a user setting
    /// error.
    pub fn is_ill_set(&self) -> bool {
        if self.block() == 0 {
            return self.llr & UB1 == 0;
        }
        if self.tr1 & 0b11 == 0b11 || self.tr1 >> 16 & 0b11 == 0b11 {
            return true;
        }
        let (source, destination) = (self.source_width(), self.destination_width());
        let from = [self.block(), self.sar, self.tr3 & 0x1FFF, self.br2 & 0xFFFF];
        let to = [self.dar, self.tr3 >> 16, self.br2 >> 16];
        from.iter().any(|value| !value.is_multiple_of(source))
            || to.iter().any(|value| !value.is_multiple_of(destination))
            || self.streams() && !self.block().is_multiple_of(destination)
    }

    /// The items of the next linked-list item, from CxLLR, or None if it
    /// updates nothing.
    pub fn next_link(&self) -> Option<Link> {
        let has = |&(register, bit): &(Linked, u32)| {
            self.llr & bit != 0 && (self.two_d || !matches!(register, Linked::Tr3 | Linked::Br2))
        };
        let registers: VecDeque<_> =
            Linked::ALL.iter().filter(|entry| has(entry)).map(|&(register, _)| register).collect();
        let addr = self.lbar | self.llr & LA;
        (self.llr & UPDATES != 0).then(|| Link {
            registers,
            addr,
            begun: false,
            conditioned: self.conditioned(),
            mode: self.mode(),
            llr: self.llr,
        })
    }
}

/// `addr` moved by `by`, back if `back` is not 0.
fn offset(addr: u32, by: u32, back: u32) -> u32 {
    if back == 0 { addr.wrapping_add(by) } else { addr.wrapping_sub(by) }
}

/// The size of a beat of `width` bytes.
pub fn size_of(width: u32) -> Size {
    match width {
        1 => Size::Byte,
        2 => Size::Half,
        _ => Size::Word,
    }
}
