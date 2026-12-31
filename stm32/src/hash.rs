//! The hash processor (HASH) of the STM32U5: RM0456 rev 7 chapter 51.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function ends the calculations, lets a write
//! go on that waited for one, and drives the DMA request. [`algorithm`] has the
//! algorithms.
//!
//! The words of a message are collected in the IN buffer of 17: a FIFO of a
//! block of 16, and HASH_DIN. Written by the core, the 17th starts the
//! calculation of the block before it. The DMA has it start with the 16th,
//! unless that is the last of the message. DCAL pads what is left and
//! calculates the digest. The DMA does the same at the end of its transfer,
//! without MDMAT.
//!
//! A block takes the time of table 486, and so does each block of the padded
//! end of a message. A key takes 2.5 times that, and the outer one of a long
//! key 2.5 more than its last blocks, which is within the factors that section
//! 51.4.11 gives. A write of HASH_DIN meanwhile stalls the bus. A debugger
//! cannot wait, so for one that is a fault. DCAL is remembered.
// TODO: measure on hardware: the time of the last block of a message and of a
// key, for which the manual has ranges, and NBWE after the key or the message of
// an HMAC (the model: 17, as after INIT).
//!
//! HASH_CSRx hold the state of a message for software to save and restore. No
//! document says what is where, so what they hold is the model's own.
//!
//! Not modelled, and a fault:
//!
//! - data or DCAL without INIT before it, or after the digest is there
//! - a key of more than 64 bytes without LKEY (section 51.4.7)
//! - changing DATATYPE between the words of a block
//! - NBLW with an empty message, which has no last word
//! - a DMA channel that goes on with another block after the one that would end
//!   the message, as the manual does not say which of them does
//! - with MDMAT, a transfer whose size is not "a multiple of four words"
//! - writing HASH_CSRx before INIT, during a calculation, or with what the
//!   model never has there
//! - Stop mode during a calculation
//! - accesses narrower than a word, for which there is "an AHB error" (section
//!   51.6).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::first;

use crate::dmamux::{Progress, Requests, request_of};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, tamp};

pub mod algorithm;

use algorithm::{Algorithm, Block, Message, WORDS, padded_key};

pub mod reg {
    pub const CR: u32 = 0x000;
    pub const DIN: u32 = 0x004;
    pub const STR: u32 = 0x008;
    /// HASH_HRA0, an alias of HASH_HR0. The others follow it.
    pub const HRA0: u32 = 0x00C;
    pub const HRA4: u32 = 0x01C;
    pub const IMR: u32 = 0x020;
    pub const SR: u32 = 0x024;
    pub const CSR0: u32 = 0x0F8;
    pub const CSR53: u32 = 0x1CC;
    pub const HR0: u32 = 0x310;
    pub const HR7: u32 = 0x32C;
}

// HASH_CR, section 51.6.1.
pub const INIT: u32 = 1 << 2;
pub const DMAE: u32 = 1 << 3;
pub const DATATYPE: u32 = 0b11 << 4;
pub const MODE: u32 = 1 << 6;
pub const NBW: u32 = 0xF << 8;
pub const CR_DINNE: u32 = 1 << 12;
pub const MDMAT: u32 = 1 << 13;
pub const LKEY: u32 = 1 << 16;
pub const ALGO: u32 = 0b11 << 17;

// HASH_STR, section 51.6.3.
pub const NBLW: u32 = 0x1F;
pub const DCAL: u32 = 1 << 8;

// HASH_IMR, section 51.6.5.
pub const DINIE: u32 = 1 << 0;
pub const DCIE: u32 = 1 << 1;

// HASH_SR, section 51.6.6.
pub const DINIS: u32 = 1 << 0;
pub const DCIS: u32 = 1 << 1;
pub const DMAS: u32 = 1 << 2;
pub const BUSY: u32 = 1 << 3;
pub const DINNE: u32 = 1 << 15;

/// The words of the IN buffer, section 51.4.4.
const IN_BUFFER: usize = WORDS + 1;
/// HASH_CSR0's reset value, which the model has in its low bits always.
const CSR0_RESET: u32 = 2;
/// How many HASH_CSRx there are.
const CONTEXT: usize = 54;
/// Those with the inner digest. Section 51.4.8: "HASH_CSR38 to HASH_CSR53
/// registers must also be saved if an HMAC operation was ongoing".
const INNER: usize = 38;
/// The time of a key, in halves of a block's, table 486 and below.
const KEY_HALVES: u64 = 5;

/// One of the registers whose reset value is 0.
const fn zero(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers of the HASH, with the reset values of section 51.6.
pub const REGISTERS: &[ModelledRegister] = &[
    zero("CR", reg::CR),
    zero("DIN", reg::DIN),
    zero("STR", reg::STR),
    zero("HRA0", reg::HRA0),
    zero("HRA1", reg::HRA0 + 4),
    zero("HRA2", reg::HRA0 + 8),
    zero("HRA3", reg::HRA0 + 12),
    zero("HRA4", reg::HRA0 + 16),
    zero("IMR", reg::IMR),
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(DINIS) },
    ModelledRegister { name: "CSR0", offset: reg::CSR0, reset: Some(CSR0_RESET) },
    zero("CSR1", reg::CSR0 + 4),
    zero("CSR2", reg::CSR0 + 8),
    zero("CSR3", reg::CSR0 + 12),
    zero("CSR4", reg::CSR0 + 16),
    zero("CSR5", reg::CSR0 + 20),
    zero("CSR6", reg::CSR0 + 24),
    zero("CSR7", reg::CSR0 + 28),
    zero("CSR8", reg::CSR0 + 32),
    zero("CSR9", reg::CSR0 + 36),
    zero("CSR10", reg::CSR0 + 40),
    zero("CSR11", reg::CSR0 + 44),
    zero("CSR12", reg::CSR0 + 48),
    zero("CSR13", reg::CSR0 + 52),
    zero("CSR14", reg::CSR0 + 56),
    zero("CSR15", reg::CSR0 + 60),
    zero("CSR16", reg::CSR0 + 64),
    zero("CSR17", reg::CSR0 + 68),
    zero("CSR18", reg::CSR0 + 72),
    zero("CSR19", reg::CSR0 + 76),
    zero("CSR20", reg::CSR0 + 80),
    zero("CSR21", reg::CSR0 + 84),
    zero("CSR22", reg::CSR0 + 88),
    zero("CSR23", reg::CSR0 + 92),
    zero("CSR24", reg::CSR0 + 96),
    zero("CSR25", reg::CSR0 + 100),
    zero("CSR26", reg::CSR0 + 104),
    zero("CSR27", reg::CSR0 + 108),
    zero("CSR28", reg::CSR0 + 112),
    zero("CSR29", reg::CSR0 + 116),
    zero("CSR30", reg::CSR0 + 120),
    zero("CSR31", reg::CSR0 + 124),
    zero("CSR32", reg::CSR0 + 128),
    zero("CSR33", reg::CSR0 + 132),
    zero("CSR34", reg::CSR0 + 136),
    zero("CSR35", reg::CSR0 + 140),
    zero("CSR36", reg::CSR0 + 144),
    zero("CSR37", reg::CSR0 + 148),
    zero("CSR38", reg::CSR0 + 152),
    zero("CSR39", reg::CSR0 + 156),
    zero("CSR40", reg::CSR0 + 160),
    zero("CSR41", reg::CSR0 + 164),
    zero("CSR42", reg::CSR0 + 168),
    zero("CSR43", reg::CSR0 + 172),
    zero("CSR44", reg::CSR0 + 176),
    zero("CSR45", reg::CSR0 + 180),
    zero("CSR46", reg::CSR0 + 184),
    zero("CSR47", reg::CSR0 + 188),
    zero("CSR48", reg::CSR0 + 192),
    zero("CSR49", reg::CSR0 + 196),
    zero("CSR50", reg::CSR0 + 200),
    zero("CSR51", reg::CSR0 + 204),
    zero("CSR52", reg::CSR0 + 208),
    zero("CSR53", reg::CSR0 + 212),
    zero("HR0", reg::HR0),
    zero("HR1", reg::HR0 + 4),
    zero("HR2", reg::HR0 + 8),
    zero("HR3", reg::HR0 + 12),
    zero("HR4", reg::HR0 + 16),
    zero("HR5", reg::HR0 + 20),
    zero("HR6", reg::HR0 + 24),
    zero("HR7", reg::HR0 + 28),
];

/// Add the HASH.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the HASH has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        request: Requests::named(&description.name, ["IN"], cx),
        signal: request_of(&description.name, "IN"),
        cr: 0,
        nblw: 0,
        imr: 0,
        status: DINIS,
        is_dma_on: false,
        core: Core::default(),
        digest: [0; 8],
        running: None,
        dcal_waiting: None,
        stalled: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// End the calculations, answer a write that waits for one, and drive the
/// request of the DMA.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        cx.access(Regs::settle);
        if let Some(stalled) = cx.regs(Regs::stalled_take) {
            let access = cx.deferred().await;
            let answer = cx.access(|regs, cx| regs.data_write(stalled, cx)).map(|()| 0);
            cx.answer(access, answer);
        }
        cx.access(Regs::request_drive);
        let now = cx.now();
        let ends = cx.regs(|regs| regs.running.map(|running| running.ends));
        let ends = ends.filter(|&ends| ends > now).map(|ends| cx.until(ends));
        first(ends.into_iter().chain([cx.written()])).await;
    }
}

/// What the HASH is given, section 51.4.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    /// A message, whose digest is the result.
    Hash,
    /// The key of an HMAC, for the inner hash.
    InnerKey,
    /// The message of an HMAC.
    Message,
    /// The key again, for the outer hash.
    OuterKey,
}

impl Step {
    const ALL: [Step; 4] = [Step::Hash, Step::InnerKey, Step::Message, Step::OuterKey];
}

/// What HASH_CSRx save.
#[derive(Clone, Copy, Debug)]
struct Core {
    /// What the last INIT selected, or None before the first.
    message: Option<Message>,
    is_key_long: bool,
    step: Step,
    /// The words in the IN buffer, the first `count` ones, swapped by DATATYPE.
    words: [u32; IN_BUFFER],
    count: usize,
    /// DATATYPE, as the last word came.
    datatype: u32,
    nbwe: u32,
    is_din_filled: bool,
    /// The inner digest of an HMAC.
    inner: [u32; 8],
}

impl Default for Core {
    fn default() -> Self {
        Core {
            message: None,
            is_key_long: false,
            step: Step::Hash,
            words: [0; IN_BUFFER],
            count: 0,
            datatype: 0,
            nbwe: 0,
            is_din_filled: false,
            inner: [0; 8],
        }
    }
}

/// A calculation, whose result is known as it starts.
#[derive(Clone, Copy, Debug)]
struct Running {
    ends: u64,
    /// NBWE after it.
    nbwe: u32,
    /// The digest that it gives, if it is the last.
    digest: Option<[u32; 8]>,
}

/// A word for HASH_DIN.
#[derive(Clone, Copy, Debug)]
struct Data {
    word: u32,
    /// It ends the transfer of the DMA.
    is_last: bool,
}

#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    request: Requests<1>,
    /// The signal of the request.
    signal: String,
    /// The bits of HASH_CR that hold what is written.
    cr: u32,
    nblw: u32,
    imr: u32,
    /// DINIS and DCIS.
    status: u32,
    /// DMAS: the DMA is enabled, or fills the block that it has begun.
    is_dma_on: bool,
    core: Core,
    digest: [u32; 8],
    running: Option<Running>,
    /// DCAL was written during the calculation that runs, with this NBLW.
    dcal_waiting: Option<u32>,
    /// A write of HASH_DIN waits for the calculation.
    stalled: Option<Data>,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Section 51.4.4 and figure 502: the word with its first bit of the message at
/// the top. The AES has the same DATATYPE, and swaps back with it too.
pub(crate) fn swapped(word: u32, datatype: u32) -> u32 {
    match datatype {
        0b00 => word,
        0b01 => word.rotate_left(16),
        0b10 => word.swap_bytes(),
        _ => word.reverse_bits(),
    }
}

impl Core {
    /// What INIT makes of HASH_CR.
    fn new(cr: u32) -> Self {
        Core {
            message: Some(Message::new(Algorithm::new(cr >> ALGO.trailing_zeros()))),
            is_key_long: cr & LKEY != 0,
            step: if cr & MODE != 0 { Step::InnerKey } else { Step::Hash },
            nbwe: IN_BUFFER as u32,
            ..Core::default()
        }
    }

    /// Whether the words are a key that is used as it is.
    fn is_short_key(&self) -> bool {
        matches!(self.step, Step::InnerKey | Step::OuterKey) && !self.is_key_long
    }

    /// The block of the key whose last word has `valid` bits, and how many
    /// blocks of a long one, which is hashed, were left with `message`.
    fn key(&self, message: &Message, valid: u32) -> (Block, u64) {
        let mut key = [0; WORDS];
        if self.is_key_long {
            let (digest, blocks) = message.finish(&self.words[..self.count], valid);
            key[..digest.len()].copy_from_slice(&digest);
            return (key, blocks);
        }
        key[..self.count].copy_from_slice(&self.words[..self.count]);
        if let Some(last) = self.count.checked_sub(1) {
            key[last] &= u32::MAX << (u32::BITS - valid);
        }
        (key, 0)
    }

    /// HASH_CSRx, in an order of the model's own.
    fn context(&self) -> [u32; CONTEXT] {
        let mut context = [0; CONTEXT];
        context[0] = CSR0_RESET;
        let Some(message) = self.message else { return context };
        context[0] |= (self.step as u32) << 4
            | u32::from(self.is_din_filled) << 6
            | self.datatype << 4
            | (self.count as u32) << 12
            | self.nbwe << 20;
        context[1] = message.blocks as u32;
        context[2] = (message.blocks >> 32) as u32;
        context[3..11].copy_from_slice(&message.state);
        context[11..11 + IN_BUFFER].copy_from_slice(&self.words);
        context[INNER..INNER + 8].copy_from_slice(&self.inner);
        context
    }

    /// Take a write of HASH_CSRx, by its number.
    fn context_write(&mut self, index: usize, value: u32) -> Result<(), PeripheralFault> {
        let Some(message) = &mut self.message else {
            return refused("writing HASH_CSRx without an INIT in HASH_CR before it");
        };
        match index {
            0 => {
                let step = Step::ALL[(value >> 4 & 0b11) as usize];
                let (count, nbwe) = (value >> 12 & 0x1F, value >> 20 & 0x1F);
                let is_one = (step == Step::Hash) == (self.step == Step::Hash)
                    && value & !0x01F1_F370 == CSR0_RESET
                    && count <= WORDS as u32
                    && nbwe <= IN_BUFFER as u32;
                if !is_one {
                    return refused("a value of HASH_CSR0 that was not read from it");
                }
                (self.step, self.is_din_filled) = (step, value & 1 << 6 != 0);
                (self.datatype, self.count, self.nbwe) =
                    (value >> 4 & DATATYPE, count as usize, nbwe);
            }
            1 => message.blocks = message.blocks >> 32 << 32 | u64::from(value),
            2 => message.blocks = message.blocks & 0xFFFF_FFFF | u64::from(value) << 32,
            3..11 => message.state[index - 3] = value,
            11..28 => self.words[index - 11] = value,
            INNER..46 => self.inner[index - INNER] = value,
            _ if value != 0 => return refused("a value of HASH_CSRx that was not read from it"),
            _ => {}
        }
        Ok(())
    }
}

impl Regs {
    /// The registers after a reset.
    fn after_reset(&self) -> Regs {
        Regs {
            cr: 0,
            nblw: 0,
            imr: 0,
            status: DINIS,
            is_dma_on: false,
            core: Core::default(),
            digest: [0; 8],
            running: None,
            dcal_waiting: None,
            stalled: None,
            ..self.clone()
        }
    }

    /// End the calculation whose time is over by `cx.cycle`, and begin with the
    /// last one that waited for it.
    fn settle(&mut self, cx: &mut BusCx) {
        while let Some(running) = self.running.filter(|running| cx.cycle >= running.ends) {
            self.running = None;
            self.core.nbwe = running.nbwe;
            if let Some(nblw) = self.dcal_waiting.take() {
                self.finish(nblw, running.ends);
                continue;
            }
            self.status |= DINIS;
            if let Some(digest) = running.digest {
                self.digest = digest;
                self.status |= DCIS;
            }
        }
    }

    /// The write that waited for a calculation, if none runs any more.
    fn stalled_take(&mut self) -> Option<Data> {
        if self.running.is_some() { None } else { self.stalled.take() }
    }

    /// Request the DMA while there is space in the block, section 51.4.9.
    fn request_drive(&mut self, cx: &mut BusCx) {
        let is_ready = self.running.is_none() && self.core.message.is_some();
        let is_requested = self.is_dma_on && is_ready && self.core.count < WORDS;
        for (driver, drive) in self.request.changes([is_requested]) {
            cx.drive(driver, drive);
        }
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let kept = DMAE | DATATYPE | MODE | MDMAT | LKEY | ALGO;
        if value & !(kept | INIT | NBW | CR_DINNE) != 0 {
            return refused("a reserved bit of HASH_CR");
        }
        self.cr = value & kept;
        if value & INIT != 0 {
            if self.stalled.is_some() {
                return refused("INIT in HASH_CR while a write of HASH_DIN waits");
            }
            self.core = Core::new(value);
            (self.running, self.dcal_waiting) = (None, None);
            (self.status, self.digest) = (DINIS, [0; 8]);
        }
        // Section 51.4.8: with DMAE cleared, the HASH "automatically fetches
        // enough data using the DMA to complete the current input block".
        self.is_dma_on = value & DMAE != 0 || self.is_dma_on && self.core.count > 0;
        self.block_start(cx.cycle);
        Ok(())
    }

    /// Take a word of the message or the key.
    fn data_write(&mut self, data: Data, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.running.is_some() {
            cx.defer()?;
            self.stalled = Some(data);
            return Ok(());
        }
        let core = &mut self.core;
        if core.message.is_none() {
            return refused("writing HASH_DIN without an INIT in HASH_CR since the last digest");
        }
        let datatype = self.cr & DATATYPE;
        if core.count > 0 && core.datatype != datatype {
            return refused("another DATATYPE in HASH_CR between the words of a block");
        }
        if core.is_short_key() && core.count == WORDS {
            return refused("a key of more than 64 bytes without LKEY in HASH_CR");
        }
        core.words[core.count] = swapped(data.word, datatype >> DATATYPE.trailing_zeros());
        (core.datatype, core.count) = (datatype, core.count + 1);
        (core.nbwe, core.is_din_filled) = (core.nbwe.saturating_sub(1), true);
        self.status &= !DINIS;
        if data.is_last {
            if self.cr & MDMAT == 0 {
                self.cr &= !DMAE;
                self.is_dma_on = false;
                self.finish(self.nblw, cx.cycle);
                return Ok(());
            }
            if !core.count.is_multiple_of(4) {
                return refused("a DMA transfer with MDMAT that is no multiple of four words");
            }
        }
        self.block_start(cx.cycle);
        Ok(())
    }

    /// Start to calculate the block that is in the IN buffer, if there is one:
    /// as the word after it comes, or with the DMA as it is there.
    fn block_start(&mut self, cycle: u64) {
        let core = &mut self.core;
        let full = if self.is_dma_on { WORDS } else { IN_BUFFER };
        // A short key is no block of a message.
        if core.is_short_key() {
            return;
        }
        let Some(message) = &mut core.message else { return };
        if core.count < full {
            return;
        }
        let (blocks, _) = core.words.as_chunks::<WORDS>();
        message.block_add(&blocks[0]);
        core.words.rotate_left(WORDS);
        core.count -= WORDS;
        self.is_dma_on &= self.cr & DMAE != 0;
        let ends = cycle + message.algorithm.cycles();
        self.running = Some(Running { ends, nbwe: WORDS as u32, digest: None });
    }

    /// Take DCAL.
    fn dcal_write(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.core.message.is_none() {
            return refused("DCAL in HASH_STR without an INIT in HASH_CR since the last digest");
        }
        if self.core.count == 0 && self.nblw != 0 {
            return refused("NBLW in HASH_STR for a message without a last word");
        }
        self.core.is_din_filled = false;
        if self.running.is_some() {
            self.dcal_waiting = Some(self.nblw);
        } else {
            self.finish(self.nblw, cx.cycle);
        }
        Ok(())
    }

    /// Start the calculation at the end of a message or a key, whose last word
    /// has `nblw` bits, or all with 0. Sections 51.4.6 and 51.4.7.
    fn finish(&mut self, nblw: u32, cycle: u64) {
        let core = &mut self.core;
        let Some(message) = core.message else { return };
        let algorithm = message.algorithm;
        let valid = if nblw == 0 { u32::BITS } else { nblw };
        let words = &core.words[..core.count];
        // The time is in halves of a block's.
        let (digest, halves) = match core.step {
            Step::Hash => {
                let (digest, blocks) = message.finish(words, valid);
                (Some(digest), 2 * blocks)
            }
            Step::Message => {
                let (inner, blocks) = message.finish(words, valid);
                (core.inner, core.step) = (inner, Step::OuterKey);
                core.message = Some(Message::new(algorithm));
                (None, 2 * blocks)
            }
            Step::InnerKey => {
                let (key, _) = core.key(&message, valid);
                core.message = Some(Message::after(algorithm, &padded_key(&key, 0x36)));
                core.step = Step::Message;
                (None, KEY_HALVES)
            }
            Step::OuterKey => {
                let (key, blocks) = core.key(&message, valid);
                let outer = Message::after(algorithm, &padded_key(&key, 0x5C));
                let inner = &core.inner[..algorithm.digest_words()];
                let (digest, _) = outer.finish(inner, u32::BITS);
                (Some(digest), KEY_HALVES + 2 * blocks)
            }
        };
        if digest.is_some() {
            core.message = None;
        }
        (core.count, core.is_din_filled) = (0, false);
        let ends = cycle + algorithm.cycles() * halves / 2;
        self.running = Some(Running { ends, nbwe: IN_BUFFER as u32, digest });
    }
}

/// Section 51.2: "accessible through 32-bit word accesses only (else an AHB
/// error is generated)".
fn size_check(size: Size) -> Result<(), PeripheralFault> {
    if size == Size::Word {
        Ok(())
    } else {
        refused("an access to a register of the HASH that is not of a word")
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        size_check(size)?;
        self.settle(cx);
        let digest = |word: u32| {
            // Section 51.6.6: with DCIS clear "zeros are returned".
            if self.status & DCIS != 0 { self.digest[word as usize] } else { 0 }
        };
        let flag = |is_set: bool, flag: u32| if is_set { flag } else { 0 };
        let Core { count, nbwe, is_din_filled, .. } = self.core;
        let count = count as u32;
        Ok(match addr - self.base {
            reg::CR => self.cr | count << 8 & NBW | flag(is_din_filled, CR_DINNE),
            // Section 51.6.2: "Reading this register returns zeros."
            reg::DIN => 0,
            reg::STR => self.nblw,
            offset @ reg::HRA0..=reg::HRA4 if offset % 4 == 0 => digest((offset - reg::HRA0) / 4),
            offset @ reg::HR0..=reg::HR7 if offset % 4 == 0 => digest((offset - reg::HR0) / 4),
            reg::IMR => self.imr,
            reg::SR => {
                self.status
                    | flag(self.is_dma_on, DMAS)
                    | flag(self.running.is_some(), BUSY)
                    | count << 9
                    | flag(is_din_filled, DINNE)
                    | nbwe << 16
            }
            offset @ reg::CSR0..=reg::CSR53 if offset % 4 == 0 => {
                // Section 51.6.7: "HASH_CSRx registers can be read only when
                // DINIS equals to 1, otherwise zeros are returned."
                let context = self.core.context()[((offset - reg::CSR0) / 4) as usize];
                flag(self.status & DINIS != 0, context)
            }
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        size_check(size)?;
        self.settle(cx);
        match addr - self.base {
            reg::CR => self.cr_write(value, cx),
            reg::DIN => {
                let progress = cx.shared::<Shared>().dma.fixed.get(&self.signal);
                let is_last = |progress: &Progress| self.is_dma_on && progress.left == 1;
                let last = progress.filter(|&progress| is_last(progress));
                if self.cr & MDMAT == 0 && last.is_some_and(|progress| progress.is_followed) {
                    return refused(
                        "a DMA channel that goes on with another block for the HASH without MDMAT",
                    );
                }
                let is_last = last.is_some();
                self.data_write(Data { word: value, is_last }, cx)
            }
            reg::STR if value & !(NBLW | DCAL) != 0 => refused("a reserved bit of HASH_STR"),
            // Section 51.6.3: with DCAL set, "the NBLW[4:0] bitfield remains
            // unchanged".
            reg::STR if value & DCAL != 0 => self.dcal_write(cx),
            reg::STR => {
                self.nblw = value;
                Ok(())
            }
            reg::IMR if value & !(DINIE | DCIE) != 0 => refused("a reserved bit of HASH_IMR"),
            reg::IMR => {
                self.imr = value;
                Ok(())
            }
            // Its other bits are read-only.
            reg::SR => {
                self.status &= value;
                Ok(())
            }
            offset @ reg::CSR0..=reg::CSR53 if offset % 4 == 0 => {
                if self.running.is_some() {
                    return refused("writing HASH_CSRx during a calculation");
                }
                self.core.context_write(((offset - reg::CSR0) / 4) as usize, value)
            }
            // Read-only.
            reg::HRA0..=reg::HRA4 | reg::HR0..=reg::HR7 => Ok(()),
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    /// Section 51.5: DCIS with DCIE, and DINIS with DINIE.
    fn interrupts(&self, _: u64) -> u64 {
        // The enables are at the bits of the flags.
        const { assert!(DINIE == DINIS && DCIE == DCIS) };
        if self.imr & self.status != 0 { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.running.is_some_and(|running| cx.cycle < running.ends) {
            return refused("Stop mode while the HASH calculates");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }

    /// TAMP erases what this holds: "automatically reset by RCC" (section
    /// 3.7.3).
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        assert_eq!(signal, tamp::u5::ERASE, "only TAMP signals the HASH");
        if self.stalled.is_some() {
            return refused("a tamper while a write of HASH_DIN waits");
        }
        *self = self.after_reset();
        Ok(())
    }
}

#[cfg(test)]
mod tests;
