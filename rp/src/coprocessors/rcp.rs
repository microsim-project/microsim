//! The redundancy coprocessor of the RP2350, the RCP: section 3.6.3 of its
//! datasheet.
//!
//! It checks assertions in hardware. One that fails is an RCP fault, which
//! requests the NMI and stalls each further instruction of the RCP until the
//! core is reset. The firmware then stands still, so it is a finding too, of
//! the kind [`FindingKind::Assertion`], which names the instruction.
//!
//! The two cores' are linked, see [`Link`]: a fault of one is one of the other
//! too, and core 0's writes the salts of both.
//!
//! The datasheet contradicts itself on the parity of the instructions: "the
//! number of 1 bits in the Opc1 field, plus the instruction parity bit, must be
//! an even number", while it is odd for each instruction that it lists, and
//! that the boot ROM and the Pico SDK use. The model goes by the latter.
//!
//! What the datasheet leaves open:
//!
//! - How long the instructions that run before there is a salt take, as the
//!   delays follow from it. Here they have no delay.
//! - Whether a random number is made from the state before or after that
//!   advances. Here it is that before, so that the first follows from the salt
//!   as it was written.
//! - What a warm reset does to a salt. Here only a reset of the chip makes it
//!   invalid. The boot ROM of core 0 writes the two only if its own is not
//!   valid, and a reset of core 1 alone, with which the Pico SDK stops that
//!   core, has it wait in the boot ROM until its salt is valid, while core 0
//!   does not write it again.
//! - What the salt of core 1 is that is "forcibly marked as valid" while core 0
//!   is a Hazard3. Here it is 0.
//! - An instruction whose bits 2 and 1 of opc2 are not zero, a CDP other than
//!   `rcp_panic`, and a panic in Non-secure state. They stop the run.
// TODO: check on hardware that a salt outlasts a warm reset.

#[cfg(test)]
mod tests;

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use microsim_arm::v8m::{Context, Coprocessor, Instruction, Operation, Outcome};
use microsim_core::{ComponentFault, FindingKind};

/// The two valid booleans.
const TRUE: u32 = 0xA500_A500;
const FALSE: u32 = 0x00C3_00C3;
/// What the two words of an integer differ by.
const PARITY: u32 = 0x9600_9600;

fn is_boolean(value: u32) -> bool {
    value == TRUE || value == FALSE
}

/// What an instruction does. Those that assert something carry whether it
/// holds, if it does not take the salt to know that.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Action {
    /// Write the salt of this core.
    Salt {
        core: u8,
        salt: u64,
    },
    CanaryStatus,
    CanaryGet {
        tag: u8,
    },
    CanaryCheck {
        tag: u8,
        canary: u32,
    },
    Assert(bool),
    RandomByte,
    CountSet(u8),
    CountCheck(u8),
    Panic,
}

/// What the RCP makes of the fields of an instruction.
enum Decoded {
    /// An instruction, and its name in the datasheet.
    Valid(Action, &'static str),
    /// It breaks the rules of section 3.6.3.3.
    Invalid,
    /// The datasheet does not say what it does.
    Unknown,
}

/// Decode an instruction (sections 3.6.3.3 and 3.6.3.7).
fn decode(operation: Operation) -> Decoded {
    let (opc1, parity, rest) = match operation {
        Operation::Mcrr { opc1, crm, .. } => (opc1, crm >> 3, 0),
        Operation::Mcr { opc1, opc2, .. }
        | Operation::Mrc { opc1, opc2, .. }
        | Operation::Cdp { opc1, opc2, .. } => (opc1, opc2 & 1, opc2 >> 1),
        Operation::Mrrc { .. } => return Decoded::Invalid,
    };
    if (opc1.count_ones() + u32::from(parity)).is_multiple_of(2) {
        return Decoded::Invalid;
    }
    let (action, name) = match operation {
        Operation::Mcr { opc1, crn, crm, value, .. } => {
            let tag = crn << 4 | crm;
            match opc1 {
                0 => (Action::CanaryCheck { tag, canary: value }, "rcp_canary_check"),
                4 => (Action::CountSet(tag), "rcp_count_set"),
                5 => (Action::CountCheck(tag), "rcp_count_check"),
                _ if tag != 0 => return Decoded::Invalid,
                1 => (Action::Assert(is_boolean(value)), "rcp_bvalid"),
                2 => (Action::Assert(value == TRUE), "rcp_btrue"),
                3 => (Action::Assert(value == FALSE), "rcp_bfalse"),
                // "The Opc1 field must be in the range 0 through 6", while no
                // instruction has 6.
                6 => return Decoded::Unknown,
                _ => return Decoded::Invalid,
            }
        }
        Operation::Mrc { opc1, crn, crm, .. } => {
            let tag = crn << 4 | crm;
            match opc1 {
                0 => (Action::CanaryGet { tag }, "rcp_canary_get"),
                _ if tag != 0 => return Decoded::Invalid,
                1 => (Action::CanaryStatus, "rcp_canary_status"),
                2 => (Action::RandomByte, "rcp_random_byte"),
                _ => return Decoded::Invalid,
            }
        }
        Operation::Mcrr { opc1, crm, values: [a, b] } => {
            let assert = |holds, name| (Action::Assert(holds), name);
            match (opc1, crm & 7) {
                (8, core @ 0..=1) => {
                    let salt = u64::from(b) << 32 | u64::from(a);
                    let name = if core == 0 { "rcp_salt_core0" } else { "rcp_salt_core1" };
                    (Action::Salt { core, salt }, name)
                }
                (0, 0) => assert(is_boolean(a) && is_boolean(b), "rcp_b2valid"),
                (1, 0) => assert(a == TRUE && b == TRUE, "rcp_b2and"),
                (2, 0) => {
                    let one = a == TRUE || b == TRUE;
                    assert(is_boolean(a) && is_boolean(b) && one, "rcp_b2or")
                }
                (3, 0) => assert(is_boolean(a ^ b), "rcp_bxorvalid"),
                (4, 0) => assert(a ^ b == TRUE, "rcp_bxortrue"),
                (5, 0) => assert(a ^ b == FALSE, "rcp_bxorfalse"),
                (6, 0) => assert(a ^ b == PARITY, "rcp_ivalid"),
                (7, 0) => assert(a == b, "rcp_iequal"),
                _ => return Decoded::Invalid,
            }
        }
        Operation::Cdp { opc1: 0, crd: 0, crn: 0, crm: 0, .. } => (Action::Panic, "rcp_panic"),
        Operation::Cdp { .. } | Operation::Mrrc { .. } => return Decoded::Unknown,
    };
    if rest == 0 { Decoded::Valid(action, name) } else { Decoded::Unknown }
}

/// The canary of the function with this tag (section 3.6.3.5).
fn canary(salt: u64, tag: u8) -> u32 {
    let [s0, s1, s2, s3, s4, ..] = salt.to_le_bytes();
    u32::from_le_bytes([0, s0 ^ s3 & tag, s1 ^ s4 & !tag, s2 ^ tag])
}

/// The random numbers that the delays are, from 24 bits of state (section
/// 3.6.3.6).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Random(u32);

impl Random {
    /// Table 119, from output bit 0 on: the six bits whose XOR it is, with the
    /// majority of the other three.
    const TAPS: [([u32; 6], [u32; 3]); 8] = [
        ([11, 3, 4, 19, 10, 14], [1, 2, 9]),
        ([4, 16, 11, 18, 9, 6], [14, 21, 16]),
        ([15, 13, 20, 21, 8, 12], [7, 22, 9]),
        ([23, 12, 7, 16, 14, 5], [17, 3, 15]),
        ([4, 19, 17, 0, 18, 7], [18, 11, 3]),
        ([7, 5, 2, 18, 11, 1], [18, 14, 7]),
        ([14, 21, 19, 6, 16, 13], [4, 14, 6]),
        ([7, 17, 6, 16, 13, 8], [9, 12, 21]),
    ];

    /// The shift registers: the lowest bit of each, its length and its taps.
    const REGISTERS: [(u32, u32, u32); 4] =
        [(20, 4, 0xC), (15, 5, 0x14), (8, 7, 0x60), (0, 8, 0xB4)];

    /// The next number.
    fn next(&mut self) -> u8 {
        let bit = |n: u32| self.0 >> n & 1;
        let mut number = 0;
        for (output, (xor, majority)) in Random::TAPS.into_iter().enumerate() {
            let ones: u32 = majority.into_iter().map(bit).sum();
            let value = xor.into_iter().map(bit).fold(u32::from(ones >= 2), |sum, bit| sum ^ bit);
            number |= (value as u8) << output;
        }
        self.advance();
        number
    }

    /// Each register shifts "the XOR reduction of (state AND taps) into the
    /// LSB". "When an LFSR's state is all-zeroes, a one bit is shifted into the
    /// LSB."
    fn advance(&mut self) {
        let mut next = 0;
        for (lowest, length, taps) in Random::REGISTERS {
            let mask = (1 << length) - 1;
            let state = self.0 >> lowest & mask;
            let bit = if state == 0 { 1 } else { (state & taps).count_ones() & 1 };
            next |= (state << 1 & mask | bit) << lowest;
        }
        self.0 = next;
    }
}

/// The delay of an instruction, while it stalls the core and until the
/// instruction has run.
#[derive(Clone, Copy, Debug)]
struct Delay {
    until: u64,
    /// The core does not wait for it any longer.
    abandoned: bool,
}

/// What links the RCPs of the two cores, and what of them outlasts the reset of
/// a core.
#[derive(Debug, Default)]
pub(crate) struct Link {
    /// The salt registers, once they are valid. Bits 63 to 40 advance with the
    /// random numbers.
    salts: Mutex<[Option<u64>; 2]>,
    /// The fault registers, one bit for each core: "an RCP fault on one core
    /// also triggers an RCP fault on other cores" (section 3.6.3.4).
    faulted: AtomicU32,
    /// A fault has happened that the other core has yet to hear of.
    news: AtomicBool,
}

impl Link {
    fn salts(&self) -> MutexGuard<'_, [Option<u64>; 2]> {
        self.salts.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// The next random number of `core`, if its salt is valid.
    fn random(&self, core: usize) -> Option<u8> {
        let mut salts = self.salts();
        let salt = salts[core].as_mut()?;
        let mut random = Random((*salt >> 40) as u32);
        let number = random.next();
        *salt = *salt & ((1 << 40) - 1) | u64::from(random.0) << 40;
        Some(number)
    }

    /// An RCP fault of either core.
    fn fault(&self) {
        self.faulted.store(0b11, Ordering::Relaxed);
        self.news.store(true, Ordering::Relaxed);
    }

    /// Whether the RCP of `core` requests its NMI.
    pub(crate) fn has_faulted(&self, core: usize) -> bool {
        self.faulted.load(Ordering::Relaxed) >> core & 1 != 0
    }

    /// Whether a fault has happened since this was last asked.
    pub(crate) fn news_take(&self) -> bool {
        self.news.load(Ordering::Relaxed) && self.news.swap(false, Ordering::Relaxed)
    }

    /// A warm reset of `core`, which ends its fault.
    pub(crate) fn core_reset(&self, core: usize) {
        self.faulted.fetch_and(!(1 << core), Ordering::Relaxed);
    }

    /// A reset of the chip: no salt is valid.
    pub(crate) fn chip_reset(&self) {
        *self.salts() = [None; 2];
    }

    /// "When core 0 is switched to RISC-V architecture and core 1 is Arm, the
    /// core 1 salt register is forcibly marked as valid" (section 3.6.3.1).
    pub(crate) fn core_1_salt_force(&self) {
        self.salts()[1].get_or_insert(0);
    }
}

/// The coprocessor of a core.
#[derive(Debug)]
pub(crate) struct Rcp {
    core: usize,
    link: Arc<Link>,
    /// The sequence counter.
    count: u8,
    delay: Option<Delay>,
    /// It stalls the core with `rcp_panic`.
    panicking: bool,
    finding: Option<&'static str>,
}

impl Rcp {
    /// That of `core`, as after its reset.
    pub(crate) fn new(core: usize, link: Arc<Link>) -> Rcp {
        Rcp { core, link, count: 0, delay: None, panicking: false, finding: None }
    }

    /// An RCP fault, for which the instruction `name` is to blame.
    fn fault(&mut self, name: &'static str) {
        self.link.fault();
        self.finding = Some(name);
    }

    /// Whether an instruction stalls until a cycle from `now` on. `own` if it
    /// has a delay of its own.
    fn stall(&mut self, now: u64, own: bool) -> Option<u64> {
        match &mut self.delay {
            // "This instruction executes once the existing countdown
            // completes."
            Some(delay) if now < delay.until => {
                delay.abandoned = false;
                return Some(delay.until);
            }
            // The instruction has waited for it.
            Some(Delay { abandoned: false, .. }) => {
                self.delay = None;
                return None;
            }
            // "If the delay counter of an abandoned instruction has already
            // expired before the next RCP instruction executes, the next
            // instruction samples a pseudorandom delay count."
            _ => self.delay = None,
        }
        let random = own.then(|| self.link.random(self.core))??;
        // "Bits 6:0 of this function are used for pseudorandom instruction
        // delays."
        let until = now + u64::from(random & 0x7F);
        (until > now).then(|| {
            self.delay = Some(Delay { until, abandoned: false });
            until
        })
    }

    /// Do what an instruction of Secure code says, and give what it reads.
    fn act(&mut self, action: Action, name: &'static str) -> u32 {
        let salt = self.link.salts()[self.core];
        let Some(salt) = salt else {
            match action {
                Action::CanaryStatus => return FALSE,
                Action::Salt { core, salt } => self.salt_set(core, salt, name),
                // "Executing any RCP instruction other than those listed above
                // unconditionally triggers an RCP fault."
                _ => self.fault(name),
            }
            return 0;
        };
        let holds = match action {
            Action::Salt { core, salt } => {
                self.salt_set(core, salt, name);
                true
            }
            Action::CanaryStatus => return TRUE,
            Action::CanaryGet { tag } => return canary(salt, tag),
            Action::CanaryCheck { tag, canary: value } => value == canary(salt, tag),
            Action::Assert(holds) => holds,
            Action::RandomByte => return self.link.random(self.core).map_or(0, u32::from),
            Action::CountSet(count) => {
                self.count = count;
                true
            }
            Action::CountCheck(count) => {
                let expected = self.count;
                self.count = self.count.wrapping_add(1);
                count == expected
            }
            Action::Panic => unreachable!("it stalls"),
        };
        if !holds {
            self.fault(name);
        }
        0
    }

    /// "Asserts that the core 0 salt register is currently invalid. Writes a
    /// 64-bit value, and marks it as valid." Likewise that of core 1.
    fn salt_set(&mut self, core: u8, salt: u64, name: &'static str) {
        let mut salts = self.link.salts();
        let register = &mut salts[usize::from(core)];
        if register.is_none() {
            *register = Some(salt);
            return;
        }
        drop(salts);
        self.fault(name);
    }
}

impl Coprocessor for Rcp {
    fn reset(&mut self) {
        *self = Rcp::new(self.core, self.link.clone());
    }

    fn execute(
        &mut self,
        Instruction { second, operation }: Instruction,
        Context { rights, now, pc }: Context,
    ) -> Result<Outcome, ComponentFault> {
        if self.link.has_faulted(self.core) {
            return Ok(Outcome::Stall(None));
        }
        let unknown = |what| Err(ComponentFault::Unsupported { pc, what });
        let decoded = decode(operation);
        if let Decoded::Unknown = decoded {
            return unknown("an instruction that the RCP's documentation does not have");
        }
        // Section 3.6.3.2: reads give zero, what might fault does nothing, and
        // there is no delay.
        if !rights.secure {
            return match decoded {
                Decoded::Valid(Action::Panic, _) => unknown("rcp_panic in Non-secure state"),
                Decoded::Valid(..) => Ok(Outcome::Done([0; 2])),
                _ => Ok(Outcome::Undefined),
            };
        }
        let Decoded::Valid(action, name) = decoded else {
            self.fault("an invalid instruction of the RCP");
            return Ok(Outcome::Done([0; 2]));
        };
        let delayed = !second && action != Action::RandomByte;
        if let Some(until) = self.stall(now, delayed) {
            return Ok(Outcome::Stall(Some(until)));
        }
        if action == Action::Panic && self.link.salts()[self.core].is_some() {
            if !self.panicking {
                self.panicking = true;
                self.finding = Some(name);
            }
            return Ok(Outcome::Stall(None));
        }
        Ok(Outcome::Done([self.act(action, name), 0]))
    }

    fn abandoned(&mut self) {
        // "The RCP responds to an abandoned transfer by asserting the
        // non-maskable interrupt."
        if self.panicking {
            self.link.fault();
        }
        if let Some(delay) = &mut self.delay {
            delay.abandoned = true;
        }
    }

    fn nmi(&self) -> bool {
        self.link.has_faulted(self.core)
    }

    fn finding(&mut self) -> Option<(FindingKind, &'static str)> {
        self.finding.take().map(|name| (FindingKind::Assertion, name))
    }
}
