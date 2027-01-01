//! The redundancy coprocessor of the RP2350, the RCP: section 3.6.3 of its
//! datasheet.
//!
//! It checks assertions in hardware. One that fails is an RCP fault, which
//! requests the NMI and stalls each further instruction of the RCP until the
//! core is reset. The firmware then stands still, so it is a finding too, of
//! the kind [`FindingKind::Assertion`], which names the instruction.
//!
//! The other core, which an RCP fault stops too, has no model.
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
//! - An instruction whose bits 2 and 1 of opc2 are not zero, a CDP other than
//!   `rcp_panic`, and a panic in Non-secure state. They stop the run.

#[cfg(test)]
mod tests;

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

/// The coprocessor of core 0.
#[derive(Debug, Default)]
pub(crate) struct Rcp {
    /// The salt, once it is written.
    salt: Option<u64>,
    /// That of the other core is written.
    other_salt: bool,
    /// Bits 63 to 40 of the salt, which advance.
    random: Option<Random>,
    /// The sequence counter.
    count: u8,
    delay: Option<Delay>,
    /// It stalls the core with `rcp_panic`.
    panicking: bool,
    /// The fault register: an RCP fault has happened.
    faulted: bool,
    finding: Option<&'static str>,
}

impl Rcp {
    /// An RCP fault, for which the instruction `name` is to blame.
    fn fault(&mut self, name: &'static str) {
        self.faulted = true;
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
        let random = self.random.as_mut().filter(|_| own)?;
        // "Bits 6:0 of this function are used for pseudorandom instruction
        // delays."
        let until = now + u64::from(random.next() & 0x7F);
        (until > now).then(|| {
            self.delay = Some(Delay { until, abandoned: false });
            until
        })
    }

    /// Do what an instruction of Secure code says, and give what it reads.
    fn act(&mut self, action: Action, name: &'static str) -> u32 {
        let Some(salt) = self.salt else {
            match action {
                Action::CanaryStatus => return FALSE,
                Action::Salt { .. } => {}
                // "Executing any RCP instruction other than those listed above
                // unconditionally triggers an RCP fault."
                _ => {
                    self.fault(name);
                    return 0;
                }
            }
            return self.salt_set(action, name);
        };
        let holds = match action {
            Action::Salt { .. } => return self.salt_set(action, name),
            Action::CanaryStatus => return TRUE,
            Action::CanaryGet { tag } => return canary(salt, tag),
            Action::CanaryCheck { tag, canary: value } => value == canary(salt, tag),
            Action::Assert(holds) => holds,
            Action::RandomByte => return self.random.as_mut().map_or(0, |r| r.next().into()),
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
    /// 64-bit value, and marks it as valid."
    fn salt_set(&mut self, action: Action, name: &'static str) -> u32 {
        match action {
            Action::Salt { core: 0, salt } if self.salt.is_none() => {
                self.salt = Some(salt);
                self.random = Some(Random((salt >> 40) as u32));
            }
            Action::Salt { core: 1, .. } if !self.other_salt => self.other_salt = true,
            _ => self.fault(name),
        }
        0
    }
}

impl Coprocessor for Rcp {
    fn reset(&mut self) {
        *self = Rcp::default();
    }

    fn execute(
        &mut self,
        Instruction { second, operation }: Instruction,
        Context { rights, now, pc }: Context,
    ) -> Result<Outcome, ComponentFault> {
        if self.faulted {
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
        if action == Action::Panic && self.salt.is_some() {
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
        self.faulted |= self.panicking;
        if let Some(delay) = &mut self.delay {
            delay.abandoned = true;
        }
    }

    fn nmi(&self) -> bool {
        self.faulted
    }

    fn finding(&mut self) -> Option<(FindingKind, &'static str)> {
        self.finding.take().map(|name| (FindingKind::Assertion, name))
    }
}
