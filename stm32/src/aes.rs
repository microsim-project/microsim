//! The AES hardware accelerator (AES) of the STM32U5: RM0456 rev 7 chapter 49.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function ends the calculations and drives
//! the DMA requests. [`cipher`] has the calculations.
//!
//! A block goes through three phases: the input of four words, the calculation,
//! which takes the time of tables 475 and 476, and the output of four words,
//! where there is one. The init phase of GCM and CCM, the key derivation and
//! CCM's final phase have no input, and begin as EN or GCMPH is written. CCF is
//! a flag only: the next block may come before it is cleared.
// TODO: measure on hardware: the wait states of AES_DINR (section 49.6: "maximum
// 3 cycles, typical 1 cycle", the model: none), whether BUSY outlasts CCF in
// GCM's payload phase, how long a key from the SAES takes, and whether GCM and CCM go on after EN
// was cleared between two blocks, as the model has it.
//!
//! With KMOD it takes a key that the [`saes`] shares.
//!
//! AES_SUSPxR hold the state of GCM and CCM for software to save and restore.
//! No document says what is where, so what they hold is the model's own.
//!
//! Not modelled, and a fault:
//!
//! - the reserved values of KMOD, CHMOD and MODE
//! - a key from the SAES (KMOD) while the AES has a valid one, and EN with KMOD
//!   still set. Section 49.4.13 has software set it to 00 before
//! - writing a register while IPRST is set, which "must be low while writing
//!   any configuration registers"
//! - writing a key register with EN or KMOD set
//! - EN with another KEYSIZE than that of the key
//! - decryption with ECB or CBC without the key derivation before it, anything
//!   else after it, and the key derivation with CTR, GCM or CCM
//! - AES_DINR and AES_DOUTR with EN clear, and AES_DINR after the final phase
//! - the header or payload phase without the init phase or the state of a
//!   suspended message, and phases in another order
//! - the final phase after EN was cleared: "the AES peripheral must not be
//!   disabled, otherwise the result is wrong"
//! - GCMPH between the words of a block or during a calculation
//! - AES_SUSPxR during a calculation, and writing them with EN set
//! - Stop mode during a calculation
//! - accesses narrower than a word: the AES is "accessible through 32-bit word
//!   single accesses only" (section 49.2).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::first;

use crate::dmamux::Requests;
use crate::hash::swapped;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, saes, tamp};

pub mod cipher;
pub(crate) mod keys;

use cipher::{Block, Calculated, Direction, Tag, ccm_is_valid};
use keys::KeyRegisters;

pub mod reg {
    pub const CR: u32 = 0x000;
    pub const SR: u32 = 0x004;
    pub const DINR: u32 = 0x008;
    pub const DOUTR: u32 = 0x00C;
    pub const KEYR0: u32 = 0x010;
    pub const KEYR3: u32 = 0x01C;
    pub const IVR0: u32 = 0x020;
    pub const IVR3: u32 = 0x02C;
    pub const KEYR4: u32 = 0x030;
    pub const KEYR7: u32 = 0x03C;
    pub const SUSP0R: u32 = 0x040;
    pub const SUSP7R: u32 = 0x05C;
    pub const IER: u32 = 0x300;
    pub const ISR: u32 = 0x304;
    pub const ICR: u32 = 0x308;
}

// AES_CR, section 49.7.1.
pub const EN: u32 = 1 << 0;
pub const DATATYPE: u32 = 0b11 << 1;
pub const MODE: u32 = 0b11 << 3;
/// The bits of CHMOD: 6:5, and 16 as the highest.
pub const CHMOD: u32 = 1 << 16 | 0b11 << 5;
pub const DMAINEN: u32 = 1 << 11;
pub const DMAOUTEN: u32 = 1 << 12;
pub const GCMPH: u32 = 0b11 << 13;
pub const KEYSIZE: u32 = 1 << 18;
pub const NPBLB: u32 = 0xF << 20;
pub const KMOD: u32 = 0b11 << 24;
pub const IPRST: u32 = 1 << 31;

// AES_SR, section 49.7.2. CCF is that of AES_ISR.
pub const RDERR: u32 = 1 << 1;
pub const WRERR: u32 = 1 << 2;
pub const BUSY: u32 = 1 << 3;
pub const KEYVALID: u32 = 1 << 7;

// AES_IER, AES_ISR and AES_ICR, sections 49.7.18 to 49.7.20.
pub const CCF: u32 = 1 << 0;
pub const RWEIF: u32 = 1 << 1;
pub const KEIF: u32 = 1 << 2;
const FLAGS: u32 = CCF | RWEIF | KEIF;

/// KMOD for a key that the SAES shares.
const SHARED: u32 = 0b10 << 24;
/// The cycles that such a key takes, a stand-in: one for each word of the
/// longest.
const TRANSFER_CYCLES: u64 = 8;

/// The bits of AES_CR whose writes are ignored with EN or BUSY set.
const CONFIGURATION: u32 = KMOD | KEYSIZE | CHMOD | MODE | DATATYPE;

/// One of the registers, all of which have 0 as their reset value.
const fn zero(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers of the AES, with the reset values of section 49.7.
pub const REGISTERS: &[ModelledRegister] = &[
    zero("CR", reg::CR),
    zero("SR", reg::SR),
    zero("DINR", reg::DINR),
    zero("DOUTR", reg::DOUTR),
    zero("KEYR0", reg::KEYR0),
    zero("KEYR1", reg::KEYR0 + 4),
    zero("KEYR2", reg::KEYR0 + 8),
    zero("KEYR3", reg::KEYR3),
    zero("IVR0", reg::IVR0),
    zero("IVR1", reg::IVR0 + 4),
    zero("IVR2", reg::IVR0 + 8),
    zero("IVR3", reg::IVR3),
    zero("KEYR4", reg::KEYR4),
    zero("KEYR5", reg::KEYR4 + 4),
    zero("KEYR6", reg::KEYR4 + 8),
    zero("KEYR7", reg::KEYR7),
    zero("SUSP0R", reg::SUSP0R),
    zero("SUSP1R", reg::SUSP0R + 4),
    zero("SUSP2R", reg::SUSP0R + 8),
    zero("SUSP3R", reg::SUSP0R + 12),
    zero("SUSP4R", reg::SUSP0R + 16),
    zero("SUSP5R", reg::SUSP0R + 20),
    zero("SUSP6R", reg::SUSP0R + 24),
    zero("SUSP7R", reg::SUSP7R),
    zero("IER", reg::IER),
    zero("ISR", reg::ISR),
    zero("ICR", reg::ICR),
];

/// Add the AES.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the AES has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        requests: Requests::named(&description.name, ["IN", "OUT"], cx),
        saes: saes::Event::new(cx),
        state: State::default(),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// End the calculations, and drive the requests of the DMA.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        cx.access(|regs, cx| {
            regs.settle(cx);
            regs.requests_drive(cx);
        });
        let ends = cx.regs(|regs| {
            let ends = regs.state.running.map(|running| running.ends);
            ends.into_iter().chain(regs.state.key_taken).min()
        });
        let ends = ends.map(|ends| cx.until(ends));
        first(ends.into_iter().chain([cx.written()])).await;
    }
}

/// CHMOD.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Chaining {
    Ecb,
    Cbc,
    Ctr,
    Gcm,
    Ccm,
}

/// What the AES does as it is enabled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Work {
    /// Mode 2.
    Derivation,
    /// A block of ECB, CBC or CTR.
    Block,
    // The phases of GCM and CCM.
    Init,
    Header,
    Payload,
    Final,
}

/// A calculation, whose result is known as it starts.
#[derive(Clone, Copy, Debug)]
struct Running {
    ends: u64,
    work: Work,
    calculated: Calculated,
}

/// What IPRST puts back.
#[derive(Clone, Debug, Default)]
struct State {
    /// AES_CR.
    cr: u32,
    ier: u32,
    /// AES_ISR.
    flags: u32,
    /// RDERR and WRERR.
    errors: u32,
    keys: KeyRegisters,
    /// The cycle at which the key from the SAES is there.
    key_taken: Option<u64>,
    /// AES_IVR3 to AES_IVR0.
    iv: Block,
    tag: Tag,
    /// The AES_SUSPxR that were written since `tag` was calculated last, a bit
    /// for each.
    restored: u8,
    /// `tag` is that of a message whose init phase is over.
    is_message_begun: bool,
    /// The words of the block that is written, swapped by DATATYPE.
    input: Block,
    input_count: usize,
    running: Option<Running>,
    /// The words that are left to read, swapped by DATATYPE.
    output: Block,
    output_left: usize,
}

#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    requests: Requests,
    saes: saes::Event,
    state: State,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Tables 475 and 476: the cycles of `work`, with a key of 128 and of 256 bits.
fn cycles(work: Work, chaining: Chaining) -> [u64; 2] {
    match (work, chaining) {
        (Work::Derivation, _) => [59, 82],
        (Work::Init, Chaining::Ccm) => [63, 87],
        (Work::Init, _) => [64, 88],
        (Work::Header, Chaining::Ccm) => [55, 79],
        (Work::Header, _) => [35, 35],
        (Work::Payload, Chaining::Ccm) => [114, 162],
        (Work::Payload | Work::Block, _) => [51, 75],
        (Work::Final, Chaining::Ccm) => [58, 82],
        (Work::Final, _) => [59, 75],
    }
}

impl State {
    fn is_enabled(&self) -> bool {
        self.cr & EN != 0
    }

    fn chaining(&self) -> Chaining {
        match (self.cr >> 14 & 0b100) | (self.cr >> 5 & 0b11) {
            0b000 => Chaining::Ecb,
            0b001 => Chaining::Cbc,
            0b010 => Chaining::Ctr,
            0b011 => Chaining::Gcm,
            _ => Chaining::Ccm,
        }
    }

    fn is_derivation(&self) -> bool {
        self.cr & MODE == 0b01 << 3
    }

    fn direction(&self) -> Direction {
        if self.cr & MODE == 0 { Direction::Encrypt } else { Direction::Decrypt }
    }

    fn work(&self) -> Work {
        if self.is_derivation() {
            return Work::Derivation;
        }
        if !matches!(self.chaining(), Chaining::Gcm | Chaining::Ccm) {
            return Work::Block;
        }
        match self.cr >> GCMPH.trailing_zeros() & 0b11 {
            0b00 => Work::Init,
            0b01 => Work::Header,
            0b10 => Work::Payload,
            _ => Work::Final,
        }
    }

    /// Section 49.7.2: BUSY is "set when transferring a shared key" or loading
    /// one (section 49.4.15), and in the "GCM payload encryption phase".
    fn is_busy(&self) -> bool {
        let is_payload = |running: Running| running.work == Work::Payload;
        let is_gcm = self.chaining() == Chaining::Gcm && self.direction() == Direction::Encrypt;
        self.keys.is_loading()
            || self.key_taken.is_some()
            || is_gcm && self.running.is_some_and(is_payload)
    }

    /// Whether a word for AES_DINR is awaited.
    fn is_input(&self) -> bool {
        // What takes no input calculates as long as EN is set, and the final
        // phase ends the message.
        let is_over = self.work() == Work::Final && !self.is_message_begun;
        self.is_enabled() && self.running.is_none() && self.output_left == 0 && !is_over
    }

    /// End the calculation whose time is over by `cycle`.
    fn settle(&mut self, cycle: u64) {
        let Some(running) = self.running.filter(|running| cycle >= running.ends) else { return };
        self.running = None;
        let Calculated { iv, tag, output } = running.calculated;
        (self.iv, self.tag) = (iv, tag);
        self.flags |= CCF;
        if let Some(output) = output {
            self.output = output.map(|word| swapped(word, self.datatype()));
            self.output_left = output.len();
        }
        match running.work {
            // Section 49.7.1: EN "is automatically cleared by hardware upon the
            // completion of the key preparation (Mode 2) and upon the
            // completion of GCM/GMAC/CCM initial phase".
            Work::Derivation => {
                self.keys.is_derived = true;
                self.cr &= !EN;
            }
            Work::Init => {
                self.is_message_begun = true;
                self.cr &= !EN;
            }
            Work::Final => self.is_message_begun = false,
            Work::Block | Work::Header | Work::Payload => {}
        }
    }

    fn datatype(&self) -> u32 {
        (self.cr & DATATYPE) >> DATATYPE.trailing_zeros()
    }

    /// Start the calculation of what is in the input.
    fn start(&mut self, cycle: u64) {
        let (key, iv, tag, input) = (self.keys.key, self.iv, self.tag, self.input);
        let (work, chaining, direction) = (self.work(), self.chaining(), self.direction());
        let padding = (self.cr & NPBLB) >> NPBLB.trailing_zeros();
        let of_tag = |tag| Calculated { iv, tag, output: None };
        let is_ccm = chaining == Chaining::Ccm;
        let calculated = match work {
            Work::Derivation => of_tag(tag),
            Work::Block => match chaining {
                Chaining::Cbc => key.cbc(direction, iv, input),
                Chaining::Ctr => key.ctr(iv, input),
                _ => key.ecb(direction, iv, input),
            },
            Work::Init if is_ccm => key.ccm_init(iv),
            Work::Init => key.gcm_init(iv),
            Work::Header if is_ccm => of_tag(key.ccm_add(tag, input)),
            Work::Header => of_tag(tag.gcm_add(input)),
            Work::Payload if is_ccm => key.ccm_payload(direction, iv, tag, input, padding),
            Work::Payload => key.gcm_payload(direction, iv, tag, input, padding),
            Work::Final if is_ccm => key.ccm_final(iv, tag),
            Work::Final => key.gcm_final(iv, tag, input),
        };
        self.input_count = 0;
        let ends = cycle + cycles(work, chaining)[usize::from(key.is_long)];
        self.running = Some(Running { ends, work, calculated });
    }

    fn cr_write(&mut self, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        let known = CONFIGURATION | IPRST | NPBLB | GCMPH | DMAOUTEN | DMAINEN | EN;
        if value & !known != 0 {
            return refused("a reserved bit of AES_CR");
        }
        if value & IPRST != 0 || self.cr & IPRST != 0 && value == 0 {
            *self = State { cr: value & IPRST, ..State::default() };
            return Ok(());
        }
        if self.cr & IPRST != 0 {
            return refused("writing AES_CR while its IPRST is set");
        }
        // Section 49.7.1: writes of these are "ignored when the BUSY flag of
        // AES_SR register is set, as well as when the EN bit of the AES_CR
        // register is set before the write access and it is not cleared by that
        // write access".
        let was_enabled = self.is_enabled();
        let is_ignored = self.is_busy() || was_enabled && value & EN != 0;
        let ignored = if is_ignored { CONFIGURATION } else { 0 };
        let value = value & !ignored | self.cr & ignored;
        let phase = (self.cr ^ value) & GCMPH;
        if !matches!(value & KMOD, 0 | SHARED) || value & MODE == MODE {
            return refused("a reserved value of KMOD or MODE in AES_CR");
        }
        if value & 1 << 16 != 0 && value & CHMOD != 1 << 16 {
            return refused("a reserved value of CHMOD in AES_CR");
        }
        let old = self.work();
        if (self.cr ^ value) & value & KMOD != 0 {
            // Section 49.4.13: "When KEYVALID is cleared, the key information
            // is automatically transfered by hardware into AES_KEYRx".
            if self.keys.is_valid {
                return refused("a key from the SAES (AES_CR KMOD) while the AES has one");
            }
            self.key_taken = Some(cycle + TRANSFER_CYCLES);
        }
        self.cr = value & !EN;
        if value & EN == 0 {
            if was_enabled {
                self.stop();
            }
            return Ok(());
        }
        if was_enabled {
            self.cr |= EN;
            return if phase != 0 { self.phase_change(old, cycle) } else { Ok(()) };
        }
        // Section 49.7.1: "The bit cannot be set as long as KEYVALID = 0."
        if self.keys.is_valid { self.enable(cycle) } else { Ok(()) }
    }

    /// Drop what a block has so far, as EN is cleared: "clearing then setting
    /// the bit re-initializes the AES peripheral".
    fn stop(&mut self) {
        if self.running.is_some() {
            self.is_message_begun = false;
        }
        self.running = None;
        (self.input_count, self.output_left) = (0, 0);
    }

    /// Take an EN that was clear.
    fn enable(&mut self, cycle: u64) -> Result<(), PeripheralFault> {
        let (work, chaining) = (self.work(), self.chaining());
        if self.cr & KMOD != 0 {
            return refused("EN in AES_CR with KMOD still that of a shared key");
        }
        if self.keys.key.is_long != (self.cr & KEYSIZE != 0) {
            return refused("EN in AES_CR with another KEYSIZE than that of the key");
        }
        let is_block_cipher = matches!(chaining, Chaining::Ecb | Chaining::Cbc);
        if work == Work::Derivation && !is_block_cipher {
            return refused("the key derivation of the AES with CTR, GCM or CCM");
        }
        let is_decryption =
            work == Work::Block && is_block_cipher && self.direction() == Direction::Decrypt;
        if is_decryption && !self.keys.is_derived {
            return refused("decryption by the AES with ECB or CBC without the key derivation");
        }
        if !is_decryption && self.keys.is_derived {
            return refused("using the key for decryption of the AES for something else");
        }
        match work {
            Work::Init if chaining == Chaining::Ccm && !ccm_is_valid(self.iv) => {
                return refused("a first block of CCM with a counter of one byte in AES_IVRx");
            }
            Work::Final => {
                return refused("the final phase of GCM or CCM after EN in AES_CR was cleared");
            }
            Work::Header | Work::Payload => {
                self.is_message_begun |= self.restored == u8::MAX;
                if !self.is_message_begun {
                    return refused("a phase of GCM or CCM without the init phase before it");
                }
            }
            Work::Derivation | Work::Init | Work::Block => self.is_message_begun = false,
        }
        self.restored = 0;
        self.cr |= EN;
        if matches!(work, Work::Derivation | Work::Init) {
            self.start(cycle);
        }
        Ok(())
    }

    /// Take another GCMPH with EN set, after the phase `old`.
    fn phase_change(&mut self, old: Work, cycle: u64) -> Result<(), PeripheralFault> {
        let new = self.work();
        if matches!(new, Work::Block | Work::Derivation) {
            // Section 49.7.1: without GCM or CCM it "has no effect".
            return Ok(());
        }
        if self.running.is_some() || self.input_count != 0 || self.output_left != 0 {
            return refused("another GCMPH in AES_CR before the end of a block");
        }
        match (old, new) {
            (Work::Header, Work::Payload) => {}
            (Work::Header | Work::Payload, Work::Final) => {
                if self.chaining() == Chaining::Ccm {
                    self.start(cycle);
                }
            }
            _ => return refused("the phases of GCM or CCM in another order"),
        }
        Ok(())
    }

    /// Take a word of a block.
    fn input_write(&mut self, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        if !self.is_enabled() {
            return refused("writing AES_DINR with EN in AES_CR clear");
        }
        // Section 49.4.18: "during the computation phase or during the output
        // phase", without an effect on AES_DINR.
        if self.running.is_some() || self.output_left != 0 {
            self.errors |= WRERR;
            self.flags |= RWEIF;
            return Ok(());
        }
        if !self.is_input() {
            return refused("writing AES_DINR after the final phase of GCM or CCM");
        }
        // Section 49.4.10: "In the final phase, data is written to AES_DINR
        // normally (no swapping)".
        let datatype = if self.work() == Work::Final { 0 } else { self.datatype() };
        self.input[self.input_count] = swapped(value, datatype);
        self.input_count += 1;
        if self.input_count == self.input.len() {
            self.start(cycle);
        }
        Ok(())
    }

    fn output_read(&mut self) -> Result<u32, PeripheralFault> {
        if !self.is_enabled() {
            return refused("reading AES_DOUTR with EN in AES_CR clear");
        }
        // Section 49.4.18: an unexpected read "returns zero".
        if self.output_left == 0 {
            self.errors |= RDERR;
            self.flags |= RWEIF;
            return Ok(0);
        }
        let word = self.output[self.output.len() - self.output_left];
        self.output_left -= 1;
        Ok(word)
    }

    /// Take a write of AES_KEYRx, sections 49.4.15 and 49.7.2.
    fn key_write(&mut self, index: usize, value: u32) -> Result<(), PeripheralFault> {
        if self.is_enabled() || self.cr & KMOD != 0 {
            return refused("writing AES_KEYRx with EN or KMOD in AES_CR set");
        }
        let is_long = self.cr & KEYSIZE != 0;
        self.keys.write(index, value, is_long, &mut self.flags);
        Ok(())
    }

    /// The word of the tag that AES_SUSPxR `index` has, in the model's order.
    fn suspend_word(&mut self, index: usize) -> &mut u32 {
        let Tag { sum, subkey } = &mut self.tag;
        if index < sum.len() { &mut sum[index] } else { &mut subkey[index - sum.len()] }
    }

    fn suspend_read(&mut self, index: usize) -> Result<u32, PeripheralFault> {
        // Section 49.7.17: "Reading these registers while AES is disabled
        // returns 0x0000 0000."
        if !self.is_enabled() {
            return Ok(0);
        }
        if self.running.is_some() {
            return refused("reading AES_SUSPxR during a calculation");
        }
        Ok(*self.suspend_word(index))
    }

    fn suspend_write(&mut self, index: usize, value: u32) -> Result<(), PeripheralFault> {
        if self.is_enabled() {
            return refused("writing AES_SUSPxR with EN in AES_CR set");
        }
        *self.suspend_word(index) = value;
        self.restored |= 1 << index;
        // Until all are written, there is no message to go on with.
        self.is_message_begun = false;
        Ok(())
    }

    fn write(&mut self, offset: u32, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        if offset == reg::CR {
            return self.cr_write(value, cycle);
        }
        if self.cr & IPRST != 0 {
            return refused("writing a register of the AES while IPRST in AES_CR is set");
        }
        let index = |first: u32| ((offset - first) / 4) as usize;
        match offset {
            reg::DINR => self.input_write(value, cycle),
            reg::KEYR0..=reg::KEYR3 => self.key_write(index(reg::KEYR0), value),
            reg::KEYR4..=reg::KEYR7 => self.key_write(index(reg::KEYR4) + 4, value),
            // Section 49.4.16: writes "when the AES peripheral is enabled have
            // no effect", and section 49.4.5: nor have those in Mode 2.
            reg::IVR0..=reg::IVR3 if self.is_enabled() || self.is_derivation() => Ok(()),
            reg::IVR0..=reg::IVR3 => {
                self.iv[3 - index(reg::IVR0)] = value;
                Ok(())
            }
            reg::SUSP0R..=reg::SUSP7R => self.suspend_write(index(reg::SUSP0R), value),
            reg::IER if value & !FLAGS != 0 => refused("a reserved bit of AES_IER"),
            reg::IER => {
                self.ier = value;
                Ok(())
            }
            // Embassy's driver writes all ones.
            reg::ICR => {
                self.flags &= !value;
                if value & RWEIF != 0 {
                    self.errors = 0;
                }
                Ok(())
            }
            // AES_SR, AES_DOUTR and AES_ISR are read-only.
            _ => Ok(()),
        }
    }

    fn read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        let flag = |is_set: bool, flag: u32| if is_set { flag } else { 0 };
        Ok(match offset {
            reg::CR => self.cr,
            reg::SR => {
                self.flags & CCF
                    | self.errors
                    | flag(self.is_busy(), BUSY)
                    | flag(self.keys.is_valid, KEYVALID)
            }
            reg::DOUTR => return self.output_read(),
            reg::IVR0..=reg::IVR3 => self.iv[3 - ((offset - reg::IVR0) / 4) as usize],
            reg::SUSP0R..=reg::SUSP7R => {
                return self.suspend_read(((offset - reg::SUSP0R) / 4) as usize);
            }
            reg::IER => self.ier,
            reg::ISR => self.flags,
            // The others are write-only. Section 1.2: "Reading this bit returns
            // the reset value."
            _ => 0,
        })
    }
}

impl Regs {
    /// End what is over by now.
    fn settle(&mut self, cx: &mut BusCx) {
        self.state.settle(cx.cycle);
        if self.state.key_taken.is_none_or(|ends| cx.cycle < ends) {
            return;
        }
        // Section 49.7.1: "The key value is available in key registers when
        // BUSY bit is cleared and KEYVALID is set in the AES_SR register. Key
        // error flag KEIF is set otherwise".
        self.state.key_taken = None;
        match self.saes.key_take(self.state.cr & KEYSIZE != 0, cx) {
            Some(key) => self.state.keys.load(key, self.state.flags),
            None => self.state.flags |= KEIF,
        }
    }

    /// Request the DMA in the input and the output phase, section 49.4.17.
    fn requests_drive(&mut self, cx: &mut BusCx) {
        let state = &self.state;
        let is_in = state.cr & DMAINEN != 0 && state.is_input();
        let is_out = state.cr & DMAOUTEN != 0 && state.output_left != 0;
        for (driver, drive) in self.requests.changes([is_in, is_out]) {
            cx.drive(driver, drive);
        }
    }

    /// The offset of `addr`, if there is a register and `size` is a word.
    fn offset(&self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        if size != Size::Word {
            return refused("an access to a register of the AES that is not of a word");
        }
        let offset = addr - self.base;
        if REGISTERS.iter().any(|register| register.offset == offset) {
            Ok(offset)
        } else {
            Err(self.names.no_model(offset))
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, size)?;
        self.settle(cx);
        if offset == reg::DOUTR {
            cx.wake();
        }
        self.state.read(offset)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr, size)?;
        self.settle(cx);
        self.state.write(offset, value, cx.cycle)
    }
}

impl Registers for Regs {
    /// Section 49.5, table 474.
    fn interrupts(&self, _: u64) -> u64 {
        if self.state.ier & self.state.flags != 0 { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.settle(cx);
        if mode.is_some() && (self.state.running.is_some() || self.state.key_taken.is_some()) {
            return refused("Stop mode while the AES calculates");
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
        assert_eq!(signal, tamp::u5::ERASE, "only TAMP signals the AES");
        self.state = State::default();
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests;
