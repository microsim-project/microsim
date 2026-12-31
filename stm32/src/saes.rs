//! The secure AES coprocessor (SAES) of the STM32U5: RM0456 rev 7 chapter 50.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function ends the calculations and drives
//! the DMA requests. The calculations are those of [`crate::aes::cipher`].
//!
//! It works on a clock of its own, the SHSI, or half of that with SAESSEL in
//! RCC. A block takes the cycles of table 482. While the SHSI is off, what the
//! SAES does stands still, and BUSY stays set.
//!
//! After a reset in RCC the SAES fetches a random number from the RNG, with
//! BUSY set. The fetch does not end while the RNG has no clock in RCC, as
//! Embassy's driver has it: the SAES "never leaves its busy state if the RNG is
//! not running". Section 50.4.15 instead has RNGEIF for a failure, which the
//! model never sets.
// TODO: measure on hardware:
//
// - how long the fetch and the loading of a hardware key take
// - whether the fetch needs RNGEN too
// - whether another KEYSIZE starts a fetch, as Embassy's driver has it. The manual and ST's HAL,
//   which does not wait there, do not
// - whether an access of the other security context to any register is a key error, as here by
//   section 50.7.1, or only one to SAES_CR or SAES_DOUTR, as section 50.7.18 has it, and what
//   becomes of the access
// - whether a hardware key is loaded again as KMOD, CHMOD or KEYSIZE changes with the same KEYSEL.
//   The manual has the key depend on them, and has the same KEYSEL load nothing while KEYVALID is
//   set. ST's HAL sets KMOD after KEYSEL.
//!
//! The derived hardware unique key (DHUK) is a stand-in, as no document has the
//! real one, nor could software read it. It depends on what the manual has it
//! depend on: KEYSEL, KSHAREID, KMOD, CHMOD and KEYSIZE. It is the same for
//! every chip, as section 3.8.1 has it for RDP at level 0. The model has that
//! at the other levels too. So what is encrypted with it differs from
//! hardware, and decrypts only here.
//!
//! With KMOD the SAES decrypts a key for itself (wrapped) or for the AES
//! (shared), which takes it with KMOD in AES_CR.
//!
//! With TrustZone on, Secure and Non-secure code are two security contexts. An
//! access by the other than the one that loaded the key, if KEYPROT or KEYSEL
//! protects it, sets KEIF and has the SAES forget the key. Each has a DHUK of
//! its own (section 50.4.12).
//!
//! Not modelled, and a fault:
//!
//! - the boot hardware key (KEYSEL 010 and 100), which a secure application
//!   reads from TAMP's backup registers
//! - the reserved values of KEYSEL, KSHAREID, KMOD, CHMOD and MODE. On hardware
//!   CTR "behaves as ECB", as Embassy's driver has it
//! - writing a register while IPRST is set, which "must be low while writing
//!   any configuration registers"
//! - writing a key register with EN set, or with KEYSEL other than 000
//! - EN with another KEYSIZE than that of the key, and during the fetch
//! - decryption without the key derivation before it, and anything else after
//!   it
//! - wrapping or unwrapping a key without a hardware key
//! - SAES_DINR and SAES_DOUTR with EN clear
//! - Stop mode while it works
//! - accesses narrower than a word, which "generate an AHB error" (section
//!   50.1).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId, Square};
use microsim_core::sim::{Time, first};

use crate::aes::cipher::{Block, Calculated, Direction, Key};
use crate::aes::keys::KeyRegisters;
pub use crate::aes::{
    BUSY, CCF, CHMOD, DATATYPE, DMAINEN, DMAOUTEN, EN, IPRST, KEIF, KEYSIZE, KEYVALID, KMOD, MODE,
    RDERR, RWEIF, WRERR,
};
use crate::dmamux::Requests;
use crate::gate::Gate;
use crate::hash::swapped;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, mco, tamp,
};

pub mod reg {
    pub use crate::aes::reg::{
        CR, DINR, DOUTR, ICR, IER, ISR, IVR0, IVR3, KEYR0, KEYR3, KEYR4, KEYR7, SR,
    };
}

// SAES_CR, section 50.7.1. The other bits are where the AES has them.
pub const KEYPROT: u32 = 1 << 19;
pub const KSHAREID: u32 = 0b11 << 26;
pub const KEYSEL: u32 = 0b111 << 28;
/// KEYSEL for the DHUK and for the test mode key.
pub const DHUK: u32 = 0b001 << 28;
pub const TEST_KEY: u32 = 0b111 << 28;
/// KMOD for a wrapped and for a shared key.
pub const WRAPPED: u32 = 0b01 << 24;
pub const SHARED: u32 = 0b10 << 24;

/// The bit of SAES_IER, SAES_ISR and SAES_ICR that the AES does not have:
/// sections 50.7.17 to 50.7.19.
pub const RNGEIF: u32 = 1 << 3;
const FLAGS: u32 = CCF | RWEIF | KEIF | RNGEIF;

/// What a hardware key depends on.
const CONTEXT: u32 = KSHAREID | KMOD | KEYSIZE | CHMOD;
/// The bits of SAES_CR whose writes are ignored with EN or BUSY set.
const CONFIGURATION: u32 = KEYSEL | CONTEXT | KEYPROT | MODE | DATATYPE;

/// The cycles of the fetch of a random number, a stand-in.
const FETCH_CYCLES: u64 = 256;
/// The cycles of the loading of a hardware key, a stand-in: those of a block.
const LOAD_CYCLES: u64 = 528;

/// The stand-in for the root hardware unique key (RHUK).
const RHUK: Key = Key {
    words: [
        0x6D69_6372,
        0x6F73_696D,
        0x2052_4855,
        0x4B20_7374,
        0x616E_642D,
        0x696E_2066,
        0x6F72_2052,
        0x4450_2030,
    ],
    is_long: true,
};

/// One of the registers, all of which have 0 as their reset value.
const fn zero(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers of the SAES, with the reset values of section 50.7.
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
    zero("IER", reg::IER),
    zero("ISR", reg::ISR),
    zero("ICR", reg::ICR),
];

/// The net that changes as the AES fails to take a key.
const EVENT: &str = "SAES_EVT";

/// What the SAES and the AES tell each other.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sharing {
    /// The key in SAES_KEYRx, while the SAES shares it.
    key: Option<Key>,
    /// BUSY, with which the SAES keeps the RNG from the PKA.
    is_busy: bool,
    /// The AES has asked for a key of another size.
    is_mismatched: bool,
}

impl Sharing {
    /// BUSY in SAES_SR, as the SAES last had its clock.
    pub fn is_busy(&self) -> bool {
        self.is_busy
    }
}

/// How the AES's model takes a key from the SAES.
#[derive(Clone, Debug)]
pub struct Event {
    driver: DriverId,
    is_high: bool,
}

impl Event {
    pub fn new(cx: &mut Context) -> Event {
        let net = cx.signal(EVENT);
        let driver = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
        cx.sim.drive(driver, Drive::Low);
        Event { driver, is_high: false }
    }

    /// The key that the SAES shares, if it does and it is of 256 bits just if
    /// `is_long`. The SAES hears of another size.
    ///
    /// Section 50.4.10: if the "KEYSIZE value of AES and SAES differs, the key
    /// sharing fails and the KEIF flag is raised in both peripherals."
    pub fn key_take(&mut self, is_long: bool, cx: &mut BusCx) -> Option<Key> {
        let key = cx.shared::<Shared>().u5.saes.key?;
        if key.is_long == is_long {
            return Some(key);
        }
        cx.shared_mut::<Shared>().u5.saes.is_mismatched = true;
        self.is_high = !self.is_high;
        cx.drive(self.driver, if self.is_high { Drive::High } else { Drive::Low });
        None
    }
}

/// Add the SAES.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the SAES has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        requests: Requests::named(&description.name, ["IN", "OUT"], cx),
        clock: cx.signal(mco::SAES),
        event: cx.signal(EVENT),
        rng_gate: cx.gate("RNG"),
        state: State::after_reset(),
        counted: Counted { clock: None, until: Time::ZERO },
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// End what the SAES does, and drive the requests of the DMA.
async fn behaviour(cx: Cx<Regs>) {
    let (clock, event) = cx.regs(|regs| (regs.clock, regs.event));
    loop {
        let ends = cx.access(|regs, cx| {
            regs.settle(cx);
            regs.requests_drive(cx);
            regs.ends(cx)
        });
        let changes = [cx.written(), cx.wave_changed(clock), cx.changed(event), cx.clock_changed()];
        first(changes.into_iter().chain(ends.map(|ends| cx.until(ends)))).await;
    }
}

/// What takes time.
#[derive(Clone, Copy, Debug)]
enum Kind {
    /// The random number from the RNG.
    Fetch,
    /// The loading of the key that KEYSEL has.
    Load,
    /// Mode 2.
    Derivation,
    /// A block, whose result is known as it starts.
    Block(Calculated),
}

#[derive(Clone, Copy, Debug)]
struct Work {
    kind: Kind,
    /// How many cycles of the SAES's clock are left.
    left: u64,
}

/// Up to when the cycles are counted, and the clock since.
#[derive(Clone, Copy, Debug)]
struct Counted {
    clock: Option<Square>,
    until: Time,
}

/// What IPRST puts back.
#[derive(Clone, Debug, Default)]
struct State {
    /// SAES_CR.
    cr: u32,
    ier: u32,
    /// SAES_ISR.
    flags: u32,
    /// RDERR and WRERR.
    errors: u32,
    keys: KeyRegisters,
    /// The words of a key of 256 bits of which one block is decrypted.
    half_key: Option<Block>,
    /// The key was decrypted to be shared.
    is_shared: bool,
    /// Whether the access being made is of Secure code, and whether the one
    /// that loaded the key was. Without TrustZone, none is.
    is_by_secure: bool,
    is_key_secure: bool,
    /// SAES_IVR3 to SAES_IVR0.
    iv: Block,
    /// The words of the block that is written, swapped by DATATYPE.
    input: Block,
    input_count: usize,
    work: Option<Work>,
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
    /// The net of the SAES's clock.
    clock: NetId,
    event: NetId,
    rng_gate: Gate,
    state: State,
    counted: Counted,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The key that KEYSEL in `cr` selects, where it is not that of the software.
///
/// Section 50.4.12: "Secure SAES uses secure DHUK. Nonsecure SAES uses
/// nonsecure DHUK."
fn hardware_key(cr: u32, is_secure: bool) -> Key {
    let is_long = cr & KEYSIZE != 0;
    if cr & KEYSEL == TEST_KEY {
        // Section 50.7.1: "256-bit hardware constant 0xA5A5...A5A5".
        return Key { words: [0xA5A5_A5A5; 8], is_long };
    }
    let mut words = [0; 8];
    for (number, half) in (0..).zip(words.as_chunks_mut::<4>().0) {
        let input = [cr & (KEYSEL | CONTEXT), number, is_secure.into(), 0];
        let output = RHUK.ecb(Direction::Encrypt, [0; 4], input).output;
        *half = output.expect("ECB has an output");
    }
    Key { words, is_long }
}

impl State {
    /// The state after a reset, which starts with the fetch of a random number.
    fn after_reset() -> State {
        let fetch = Work { kind: Kind::Fetch, left: FETCH_CYCLES };
        State { work: Some(fetch), ..State::default() }
    }

    fn is_enabled(&self) -> bool {
        self.cr & EN != 0
    }

    fn is_long(&self) -> bool {
        self.cr & KEYSIZE != 0
    }

    fn is_derivation(&self) -> bool {
        self.cr & MODE == 0b01 << 3
    }

    fn direction(&self) -> Direction {
        if self.cr & MODE == 0 { Direction::Encrypt } else { Direction::Decrypt }
    }

    /// The block that is decrypted is that of a key.
    fn is_unwrapping(&self) -> bool {
        self.cr & KMOD != 0 && self.direction() == Direction::Decrypt
    }

    /// Section 50.7.2: BUSY is "set upon SAES initialization, upon fetching
    /// random number from the RNG", and while a key is loaded (section
    /// 50.4.12).
    fn is_busy(&self) -> bool {
        let is_waiting = |work: Work| matches!(work.kind, Kind::Fetch | Kind::Load);
        self.keys.is_loading() || self.work.is_some_and(is_waiting)
    }

    /// Whether a word for SAES_DINR is awaited.
    fn is_input(&self) -> bool {
        self.is_enabled() && self.work.is_none() && self.output_left == 0
    }

    fn work_start(&mut self, kind: Kind, cycles: u64) {
        self.work = Some(Work { kind, left: cycles });
    }

    /// Take what the work `kind` gives.
    fn work_end(&mut self, kind: Kind) {
        self.work = None;
        match kind {
            Kind::Fetch => {}
            Kind::Load => self.keys.load(hardware_key(self.cr, self.is_key_secure), self.flags),
            // Section 50.7.1: EN "is automatically cleared by hardware upon the
            // completion of the key preparation (Mode 2)".
            Kind::Derivation => {
                self.keys.is_derived = true;
                self.cr &= !EN;
                self.flags |= CCF;
            }
            Kind::Block(Calculated { iv, output, .. }) => {
                self.iv = iv;
                self.flags |= CCF;
                let output = output.expect("ECB and CBC have an output");
                let output = output.map(|word| swapped(word, self.datatype()));
                if self.is_unwrapping() {
                    self.key_unwrap(output);
                } else {
                    (self.output, self.output_left) = (output, output.len());
                }
            }
        }
    }

    /// Take a decrypted block of a key, the first of which has its highest
    /// words, into the key registers.
    ///
    /// Section 50.7.1: "At the end of the decryption process, if KMOD[1:0] is
    /// other than zero, KEYSEL[2:0] is cleared."
    fn key_unwrap(&mut self, block: Block) {
        let is_long = self.is_long();
        if is_long && self.half_key.is_none() {
            self.half_key = Some(block);
            return;
        }
        let mut words = [0; 8];
        let blocks = [Some(block), self.half_key.take()];
        for (words, block) in words.as_chunks_mut::<4>().0.iter_mut().zip(blocks) {
            let [a, b, c, d] = block.unwrap_or_default();
            *words = [d, c, b, a];
        }
        self.keys.load(Key { words, is_long }, self.flags);
        self.cr &= !KEYSEL;
        self.is_shared = self.cr & KMOD == SHARED;
    }

    fn datatype(&self) -> u32 {
        (self.cr & DATATYPE) >> DATATYPE.trailing_zeros()
    }

    fn key_forget(&mut self) {
        self.keys = KeyRegisters::default();
        (self.half_key, self.is_shared) = (None, false);
    }

    /// Take note of who makes an access. Returns whether that is an error, as
    /// the key is protected from them.
    ///
    /// Section 50.7.1, of KEYPROT: "When KEYVALID is set, key error flag (KEIF)
    /// is set when an access to any registers is detected, this access having a
    /// security context […] that does not match the one of the application that
    /// loaded the key", and KEYSEL does the same. Section 50.7.18: "In this
    /// case, KEYVALID and EN bits are cleared."
    fn context_take(&mut self, is_secure: bool) -> bool {
        self.is_by_secure = is_secure;
        let is_protected = self.keys.is_valid && self.cr & (KEYPROT | KEYSEL) != 0;
        let is_error = is_protected && self.is_key_secure != is_secure;
        if is_error {
            self.flags |= KEIF;
            self.cr &= !EN;
            self.stop();
            self.key_forget();
        }
        is_error
    }

    /// Forget the key, and load the one that KEYSEL has, if any.
    fn key_select(&mut self) {
        self.key_forget();
        self.is_key_secure = self.is_by_secure;
        if self.cr & KEYSEL != 0 {
            self.work_start(Kind::Load, LOAD_CYCLES);
        }
    }

    fn cr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let known = CONFIGURATION | IPRST | DMAOUTEN | DMAINEN | EN;
        if value & !known != 0 {
            return refused("a reserved bit of SAES_CR");
        }
        if value & IPRST != 0 || self.cr & IPRST != 0 && value == 0 {
            *self = State { cr: value & IPRST, ..State::default() };
            return Ok(());
        }
        if self.cr & IPRST != 0 {
            return refused("writing SAES_CR while its IPRST is set");
        }
        // Section 50.7.1: writes of these are "ignored when the BUSY flag of
        // SAES_SR register is set, as well as when the EN bit of the SAES_CR
        // register is set before the write access and it is not cleared by that
        // write access".
        let (old, was_enabled) = (self.cr, self.is_enabled());
        let is_ignored = self.is_busy() || was_enabled && value & EN != 0;
        let ignored = if is_ignored { CONFIGURATION } else { 0 };
        let value = value & !ignored | old & ignored;
        if value & KMOD == KMOD || value & KSHAREID != 0 || value & MODE == MODE {
            return refused("a reserved value of KMOD, KSHAREID or MODE in SAES_CR");
        }
        if !matches!(value & CHMOD, 0 | 0b0010_0000) {
            return refused("a chaining mode in SAES_CR (CHMOD) other than ECB and CBC");
        }
        match value & KEYSEL {
            0 | DHUK | TEST_KEY => {}
            0x2000_0000 | 0x4000_0000 => {
                return refused(
                    "the boot hardware key (SAES_CR KEYSEL), which a secure application loads",
                );
            }
            _ => return refused("a reserved value of KEYSEL in SAES_CR"),
        }
        self.cr = value & !EN;
        if was_enabled {
            if value & EN != 0 {
                self.cr |= EN;
                return Ok(());
            }
            self.stop();
        }
        self.is_shared &= value & KMOD == SHARED;
        // "Repeated writing of KEYSEL[2:0] with the same non-zero value only
        // triggers the loading of DHUK or BHK if KEYVALID = 0."
        let is_stale = value & KEYSEL != 0
            && !self.is_busy()
            && (!self.keys.is_valid || (old ^ value) & CONTEXT != 0);
        if (old ^ value) & KEYSEL != 0 || is_stale {
            self.key_select();
        }
        // "The bit cannot be set as long as KEYVALID = 0."
        if value & EN != 0 && self.keys.is_valid { self.enable() } else { Ok(()) }
    }

    /// Drop what a block has so far, as EN is cleared: "clearing then setting
    /// the bit re-initializes the SAES peripheral".
    fn stop(&mut self) {
        self.work = None;
        (self.input_count, self.output_left) = (0, 0);
    }

    /// Take an EN that was clear.
    fn enable(&mut self) -> Result<(), PeripheralFault> {
        if self.work.is_some() {
            return refused("EN in SAES_CR while the SAES fetches a random number, with BUSY set");
        }
        if self.keys.key.is_long != self.is_long() {
            return refused("EN in SAES_CR with another KEYSIZE than that of the key");
        }
        self.wrapping_check()?;
        let is_decryption = !self.is_derivation() && self.direction() == Direction::Decrypt;
        if is_decryption && !self.keys.is_derived {
            return refused("decryption by the SAES without the key derivation");
        }
        if !is_decryption && self.keys.is_derived {
            return refused("using the key for decryption of the SAES for something else");
        }
        self.cr |= EN;
        if self.is_derivation() {
            self.work_start(Kind::Derivation, if self.is_long() { 324 } else { 200 });
        }
        Ok(())
    }

    /// Section 50.4.9: "SAES cannot unwrap a key using an unwrapped key", and
    /// has a hardware key to wrap one with.
    fn wrapping_check(&self) -> Result<(), PeripheralFault> {
        if self.cr & KMOD != 0 && self.cr & KEYSEL == 0 {
            return refused("a wrapped or shared key in the SAES (KMOD) without a hardware key");
        }
        Ok(())
    }

    /// Take a word of a block.
    fn input_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if !self.is_enabled() {
            return refused("writing SAES_DINR with EN in SAES_CR clear");
        }
        // Section 50.4.15: "during the computation phase or during the output
        // phase", without an effect on SAES_DINR.
        if !self.is_input() {
            self.errors |= WRERR;
            self.flags |= RWEIF;
            return Ok(());
        }
        self.wrapping_check()?;
        self.input[self.input_count] = swapped(value, self.datatype());
        self.input_count += 1;
        if self.input_count == self.input.len() {
            self.input_count = 0;
            let (key, iv, input) = (self.keys.key, self.iv, self.input);
            let calculated = match self.cr & CHMOD {
                0 => key.ecb(self.direction(), iv, input),
                _ => key.cbc(self.direction(), iv, input),
            };
            self.work_start(Kind::Block(calculated), if self.is_long() { 743 } else { 528 });
        }
        Ok(())
    }

    fn output_read(&mut self) -> Result<u32, PeripheralFault> {
        if !self.is_enabled() {
            return refused("reading SAES_DOUTR with EN in SAES_CR clear");
        }
        // Section 50.4.15: an unexpected read "returns zero".
        if self.output_left == 0 {
            self.errors |= RDERR;
            self.flags |= RWEIF;
            return Ok(0);
        }
        let word = self.output[self.output.len() - self.output_left];
        self.output_left -= 1;
        Ok(word)
    }

    fn key_write(&mut self, index: usize, value: u32) -> Result<(), PeripheralFault> {
        if self.is_enabled() || self.cr & KEYSEL != 0 {
            return refused("writing SAES_KEYRx with EN or KEYSEL in SAES_CR set");
        }
        self.is_shared = false;
        self.is_key_secure = self.is_by_secure;
        let is_long = self.is_long();
        self.keys.write(index, value, is_long, &mut self.flags);
        Ok(())
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        if offset == reg::CR {
            return self.cr_write(value);
        }
        if self.cr & IPRST != 0 {
            return refused("writing a register of the SAES while IPRST in SAES_CR is set");
        }
        let index = |first: u32| ((offset - first) / 4) as usize;
        match offset {
            reg::DINR => self.input_write(value)?,
            reg::KEYR0..=reg::KEYR3 => self.key_write(index(reg::KEYR0), value)?,
            reg::KEYR4..=reg::KEYR7 => self.key_write(index(reg::KEYR4) + 4, value)?,
            // Section 50.4.13: writes "when the SAES peripheral is enabled have
            // no effect", and section 50.4.5: nor have those in Mode 2.
            reg::IVR0..=reg::IVR3 if self.is_enabled() || self.is_derivation() => {}
            reg::IVR0..=reg::IVR3 => self.iv[3 - index(reg::IVR0)] = value,
            reg::IER if value & !FLAGS != 0 => return refused("a reserved bit of SAES_IER"),
            reg::IER => self.ier = value,
            // Embassy's driver writes all ones.
            reg::ICR => self.flags_clear(value),
            // SAES_SR, SAES_DOUTR and SAES_ISR are read-only.
            _ => {}
        }
        Ok(())
    }

    fn flags_clear(&mut self, value: u32) {
        self.flags &= !value;
        if value & RWEIF != 0 {
            self.errors = 0;
        }
        // Section 50.4.15: "Upon a key selection error, clearing the KEIF flag
        // automatically restarts the key selection process." Without a key and
        // without BUSY, there was such an error, or there is nothing to select.
        if self.flags & KEIF == 0 && !self.keys.is_valid && !self.is_busy() {
            self.key_select();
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
            reg::IER => self.ier,
            reg::ISR => self.flags,
            // The others are write-only. Section 1.2: "Reading this bit returns
            // the reset value."
            _ => 0,
        })
    }
}

impl Regs {
    /// Bring the work up to now, and take the clock as it is.
    fn settle(&mut self, cx: &mut BusCx) {
        let now = cx.time();
        let clock = cx.nets.wave(self.clock).clock();
        let counted = std::mem::replace(&mut self.counted, Counted { clock, until: now });
        let cycles = counted.clock.map_or(0, |clock| clock.rises().between(counted.until, now));
        if let Some(work) = &mut self.state.work {
            work.left = work.left.saturating_sub(cycles);
            let Work { kind, left } = *work;
            if left == 0 && (!matches!(kind, Kind::Fetch) || self.rng_gate.is_on(cx)) {
                self.state.work_end(kind);
            }
        }
        if std::mem::take(&mut cx.shared_mut::<Shared>().u5.saes.is_mismatched) {
            self.state.flags |= KEIF;
            self.state.keys.is_valid = false;
        }
        self.share(cx);
    }

    /// Tell the AES which key it may take, and the PKA whether the SAES is
    /// busy.
    ///
    /// Section 50.7.1: "This sharing is valid only while KMOD[1:0] = 10 and
    /// KEYVALID = 1."
    fn share(&self, cx: &mut BusCx) {
        let State { is_shared, keys, .. } = &self.state;
        let is_shared = *is_shared && keys.is_valid;
        let sharing = &mut cx.shared_mut::<Shared>().u5.saes;
        (sharing.key, sharing.is_busy) = (is_shared.then_some(keys.key), self.state.is_busy());
    }

    /// The cycle at which the work ends. That of a fetch without the RNG's
    /// clock ends as a register is next accessed.
    fn ends(&self, cx: &BusCx) -> Option<u64> {
        let left = self.state.work?.left;
        let clock = self.counted.clock.filter(|_| left > 0)?;
        Some(cx.clock.edge_at_or_after(clock.rises().nth_after(self.counted.until, left)?))
    }

    /// Request the DMA in the input and the output phase, section 50.4.14.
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
            return refused("an access to a register of the SAES that is not of a word");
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
        let is_error = self.state.context_take(is_secure(cx));
        if offset == reg::DOUTR || is_error {
            cx.wake();
        }
        if offset == reg::DOUTR && is_error {
            return Ok(0);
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
        // Table 644: the "hardware buses to SAES are blocked".
        let is_blocked = cx.shared::<Shared>().u5.srams.blocks_secrets(cx.cycle);
        if offset == reg::CR && value & KEYSEL != 0 && is_blocked {
            return refused(
                "a hardware key in the SAES (SAES_CR KEYSEL) while TAMP blocks or erases the \
                 device secrets",
            );
        }
        if self.state.context_take(is_secure(cx)) && offset == reg::DINR {
            return Ok(());
        }
        self.state.write(offset, value)
    }
}

/// Whether the access is of Secure code, with TrustZone on.
fn is_secure(cx: &BusCx) -> bool {
    cx.shared::<Shared>().u5.gtzc.has_trustzone() && cx.rights().secure
}

impl Registers for Regs {
    /// Section 50.5, table 481.
    fn interrupts(&self, _: u64) -> u64 {
        if self.state.ier & self.state.flags != 0 { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.settle(cx);
        if mode.is_some() && self.ends(cx).is_some() {
            return refused("Stop mode while the SAES works");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.state = initial.state.clone();
        self.counted.until = cx.time();
        Ok(())
    }

    /// TAMP erases what this holds: "automatically reset by RCC" (section
    /// 3.7.3).
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        assert_eq!(signal, tamp::u5::ERASE, "only TAMP signals the SAES");
        self.state = State::after_reset();
        self.counted.until = cx.time();
        Ok(())
    }
}

#[cfg(test)]
mod tests;
