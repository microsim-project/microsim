//! What the comparisons against other W65C02S emulators share: random
//! states, RAM that records its bus cycles, a run of the core, and the
//! report of the opcodes they disagree on.

use std::collections::{BTreeMap, BTreeSet};

use microsim_core::ComponentFault;
use microsim_wdc::{Answer, Bus, Cpu, Inputs, Registers, Step};

/// Instructions run from random states, for each opcode.
pub const CASES: u64 = 2_000;

/// Opcodes not compared, and why.
pub const SKIPPED: &[(u8, &str)] =
    &[(0xCB, "WAI waits for an interrupt"), (0xDB, "STP stops the core")];

/// A deterministic source of random numbers: xorshift64*.
pub struct Random(pub u64);

impl Random {
    pub fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    pub fn byte(&mut self) -> u8 {
        self.next() as u8
    }
}

/// A bus cycle: a read or a write of a byte at an address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cycle {
    Read(u16, u8),
    Write(u16, u8),
}

/// 64 KiB of RAM, holding a random byte at each address until written,
/// with the bytes written and every bus cycle.
#[derive(Clone)]
pub struct Ram {
    seed: u64,
    pub written: BTreeMap<u16, u8>,
    pub cycles: Vec<Cycle>,
}

impl Ram {
    pub fn byte(&self, addr: u16) -> u8 {
        self.written.get(&addr).copied().unwrap_or_else(|| {
            Random(self.seed ^ (u64::from(addr) + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15)).byte()
        })
    }

    pub fn read(&mut self, addr: u16) -> u8 {
        let value = self.byte(addr);
        self.cycles.push(Cycle::Read(addr, value));
        value
    }

    pub fn write(&mut self, addr: u16, value: u8) {
        self.written.insert(addr, value);
        self.cycles.push(Cycle::Write(addr, value));
    }

    /// The first address at which this and `other` hold different bytes.
    pub fn differs(&self, other: &Ram) -> Option<(u16, u8, u8)> {
        let addrs: BTreeSet<u16> =
            self.written.keys().chain(other.written.keys()).copied().collect();
        addrs
            .into_iter()
            .map(|addr| (addr, self.byte(addr), other.byte(addr)))
            .find(|&(_, ours, theirs)| ours != theirs)
    }
}

impl Bus for Ram {
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        Ok(Answer::Now(Ram::read(self, addr)))
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        Ram::write(self, addr, value);
        Ok(Answer::Now(()))
    }

    fn inputs(&mut self, _: u64) -> Inputs {
        Inputs::default()
    }
}

/// A random state that `seed` makes, with `opcode` at PC: the registers
/// and the RAM.
pub fn state(opcode: u8, seed: u64) -> (Registers, Ram) {
    let mut random = Random(seed);
    let pc = random.next() as u16;
    let mut ram = Ram { seed: random.next(), written: BTreeMap::new(), cycles: Vec::new() };
    ram.written.insert(pc, opcode);
    let registers = Registers {
        a: random.byte(),
        x: random.byte(),
        y: random.byte(),
        s: random.byte(),
        p: random.byte() | 0x30,
        pc,
    };
    (registers, ram)
}

/// The core's run of one instruction from `registers` and `ram`: its
/// registers after, the RAM and the cycles it counted.
pub fn run_core(registers: Registers, mut ram: Ram) -> Result<(Registers, Ram, u32), String> {
    let mut core = Cpu::with_registers(registers);
    match core.step(&mut ram) {
        Ok(Step::Ran(cycles) | Step::Reserved { cycles, .. }) => {
            Ok((core.registers(), ram, cycles))
        }
        Ok(step) => Err(format!("the core stepped to {step:?}")),
        Err(fault) => Err(format!("the core faulted: {fault}")),
    }
}

/// Run `check` from random states for every opcode, and fail on any
/// opcode that disagrees with `witness` and is not in `disagreements`,
/// or that is and agrees.
#[expect(clippy::print_stderr, reason = "names the known disagreements to whoever runs the test")]
pub fn compare(
    witness: &str,
    disagreements: &[(u8, &str)],
    check: impl Fn(u8, u64) -> Option<String>,
) {
    let mut found = BTreeMap::new();
    for opcode in 0..=255u8 {
        if SKIPPED.iter().any(|&(skipped, _)| skipped == opcode) {
            continue;
        }
        let mut failed = 0;
        let mut first = None;
        for case in 0..CASES {
            let seed = (u64::from(opcode) << 32 | case).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
            if let Some(why) = check(opcode, seed) {
                failed += 1;
                first.get_or_insert(why);
            }
        }
        if let Some(first) = first {
            found.insert(opcode, (failed, first));
        }
    }
    let mut report = String::new();
    for (opcode, (failed, first)) in &found {
        if let Some((_, why)) = disagreements.iter().find(|(known, _)| known == opcode) {
            eprintln!("{opcode:02x}: a known disagreement: {why}");
            continue;
        }
        report += &format!("{opcode:02x}: {failed} of {CASES} disagree, the first {first}\n");
    }
    assert!(report.is_empty(), "disagreements with {witness}:\n{report}");
    for (opcode, _) in disagreements {
        assert!(found.contains_key(opcode), "{opcode:02x} is listed as a disagreement, but agrees");
    }
}
