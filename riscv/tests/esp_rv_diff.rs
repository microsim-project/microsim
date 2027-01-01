//! The ESP-RISC-V CPU against the Hazard3 core, one instruction at a time.
//!
//! The Hazard3 core runs RV32I, M and the C extension as riscv-arch-test and
//! Hazard3's RTL do, so from the same state both must end in the same one. The
//! two share their arithmetic and the decoder of the C extension. What this
//! compares is what they do with them.

use std::convert::Infallible;

use microsim_core::ComponentFault;
use microsim_riscv::{Answer, Cycles, Progress, Size, esp_rv, hazard3};

/// Where the instruction is. Traps enter at address 0.
const PC: u32 = 0x0001_0000;

/// A bus with one instruction, whose data is a function of the address, and
/// which records what is written.
struct Bench {
    op: u32,
    writes: Vec<(u32, Size, u32)>,
}

type Fetch = Result<Answer<u16, Infallible>, ComponentFault>;
type Read = Result<Answer<u32, Infallible>, ComponentFault>;
type Write = Result<Answer<(), Infallible>, ComponentFault>;

impl esp_rv::Bus for Bench {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Fetch {
        Ok(Answer::Now(match addr.wrapping_sub(PC) {
            0 => self.op as u16,
            2 => (self.op >> 16) as u16,
            // c.nop
            _ => 0x0001,
        }))
    }

    fn read(&mut self, addr: u32, size: Size, _: Cycles) -> Read {
        let word = (addr & !3).wrapping_mul(0x9E37_79B9) ^ 0x5A5A_C3C3;
        let value = word >> (8 * (addr & 3));
        Ok(Answer::Now(match size {
            Size::Byte => value & 0xFF,
            Size::Half => value & 0xFFFF,
            Size::Word => value,
        }))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, _: Cycles) -> Write {
        self.writes.push((addr, size, value));
        Ok(Answer::Now(()))
    }
}

impl hazard3::Bus for Bench {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Fetch {
        esp_rv::Bus::fetch(self, addr)
    }

    fn read(&mut self, addr: u32, size: Size, cycle: Cycles) -> Read {
        esp_rv::Bus::read(self, addr, size, cycle)
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cycle: Cycles) -> Write {
        esp_rv::Bus::write(self, addr, size, value, cycle)
    }

    fn reserve(&mut self, _: u32) -> bool {
        unreachable!("no exclusive accesses are run")
    }

    fn exclusive_write(&mut self, _: u32) -> hazard3::Exclusive {
        unreachable!("no exclusive accesses are run")
    }
}

/// xorshift32, by George Marsaglia.
struct Rng(u32);

impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0
    }

    /// A value for a register: often one near a limit.
    fn value(&mut self) -> u32 {
        let value = self.next();
        match self.next() % 4 {
            0 => (value % 9).wrapping_sub(4),
            1 => (value % 9).wrapping_sub(4) ^ 0x8000_0000,
            _ => value,
        }
    }
}

/// What an instruction did: whether it was legal, the PC, the registers and the
/// writes.
#[derive(Debug, PartialEq)]
struct Outcome {
    legal: bool,
    pc: u32,
    x: Vec<u32>,
    writes: Vec<(u32, Size, u32)>,
}

fn legal(progress: &Progress<Infallible>) -> bool {
    match progress {
        Progress::Done(_) => true,
        Progress::Illegal { .. } => false,
        _ => panic!("the instruction does not finish: {progress:?}"),
    }
}

/// Run `op` on both, from the same registers, whose values are multiples of
/// `aligned`.
fn outcomes(op: u32, rng: &mut Rng, aligned: u32) -> (Outcome, Outcome) {
    let value = |n, rng: &mut Rng| if n == 0 { 0 } else { rng.value() & !(aligned - 1) };
    let x: Vec<u32> = (0..32).map(|n| value(n, rng)).collect();

    let mut bench = Bench { op, writes: Vec::new() };
    let mut cpu = esp_rv::Cpu::new(esp_rv::Config::new(PC));
    x.iter().enumerate().for_each(|(n, value)| cpu.set_x(n, *value));
    let is_legal = legal(&cpu.step(&mut bench).unwrap());
    let x_after = (0..32).map(|n| cpu.x(n)).collect();
    let ours = Outcome { legal: is_legal, pc: cpu.pc, x: x_after, writes: bench.writes };

    let mut bench = Bench { op, writes: Vec::new() };
    let config =
        hazard3::Config { reset_vector: PC, mtvec_reset: 0, hart_id: 0, irqs: 0, power_up: None };
    let mut cpu = hazard3::Cpu::new(config);
    x.iter().enumerate().for_each(|(n, value)| cpu.set_x(n, *value));
    let is_legal = legal(&cpu.step(&mut bench).unwrap());
    let x_after = (0..32).map(|n| cpu.x(n)).collect();
    let theirs = Outcome { legal: is_legal, pc: cpu.pc, x: x_after, writes: bench.writes };
    (ours, theirs)
}

/// Whether the load or store `op` is at an aligned address by its immediate,
/// with a base that is a multiple of 4. The Hazard3 traps at any other.
fn is_aligned(op: u32) -> bool {
    let low = if op & 0x7F == 0x23 { op >> 7 } else { op >> 20 };
    low & ((1 << (op >> 12 & 3)) - 1) == 0
}

/// Every instruction of RV32IM but FENCE and those of SYSTEM, with random
/// operands.
#[test]
fn the_instructions_do_as_on_hazard3() {
    // The bits that name the instruction, and which those are.
    let mut patterns: Vec<(u32, u32)> =
        vec![(0x37, 0x7F), (0x17, 0x7F), (0x6F, 0x7F), (0x67, 0x707F)];
    patterns.extend([0, 1, 4, 5, 6, 7].map(|f3| (f3 << 12 | 0x63, 0x707F)));
    patterns.extend([0, 1, 2, 4, 5].map(|f3| (f3 << 12 | 0x03, 0x707F)));
    patterns.extend([0, 1, 2].map(|f3| (f3 << 12 | 0x23, 0x707F)));
    patterns.extend([0, 2, 3, 4, 6, 7].map(|f3| (f3 << 12 | 0x13, 0x707F)));
    patterns.extend([0x1013, 0x5013, 0x4000_5013].map(|op| (op, 0xFE00_707F)));
    patterns.extend((0..8).map(|f3| (f3 << 12 | 0x33, 0xFE00_707F)));
    patterns.extend([0x4000_0033, 0x4000_5033].map(|op| (op, 0xFE00_707F)));
    patterns.extend((0..8).map(|f3| (0x0200_0033 | f3 << 12, 0xFE00_707F)));
    assert_eq!(patterns.len(), 45);

    let mut rng = Rng(0x1234_5678);
    for (bits, mask) in patterns {
        let is_access = matches!(bits & 0x7F, 0x03 | 0x23);
        let mut ran = 0;
        for _ in 0..4000 {
            let op = rng.next() & !mask | bits;
            if is_access && !is_aligned(op) {
                continue;
            }
            let (ours, theirs) = outcomes(op, &mut rng, if is_access { 4 } else { 1 });
            assert_eq!(ours, theirs, "{op:#010x}");
            assert!(ours.legal, "{op:#010x}");
            ran += 1;
        }
        assert!(ran > 900, "{bits:#010x} ran {ran} times");
    }
}

/// Whether the Hazard3 has the 16-bit instruction `c` and this core does not:
/// those of Zcb and Zcmp, and C.ADDI4SPN with an immediate of zero, which is
/// reserved.
///
/// Zc v1.0.3-1, sections 2 and 3, and RISC-V unprivileged ISA 20191213, section
/// 16.5. No test on hardware settles the last yet.
fn is_of_hazard3(c: u16) -> bool {
    c & 0xE003 == 0x8000 || c & 0xFC43 == 0x9C41 || c & 0xE003 == 0xA002 || c & 0xFFE3 == 0
}

/// Every 16-bit instruction, each from a few states.
#[test]
fn the_compressed_instructions_do_as_on_hazard3() {
    let mut rng = Rng(0x8765_4321);
    let mut same = 0;
    for c in (0..=u16::MAX).filter(|c| c & 3 != 3) {
        for _ in 0..4 {
            let (ours, theirs) = outcomes(u32::from(c), &mut rng, 4);
            if ours.legal {
                assert_eq!(ours, theirs, "{c:#06x}");
                same += 1;
            } else {
                assert!(!theirs.legal || is_of_hazard3(c), "{c:#06x} is legal on the Hazard3");
            }
        }
    }
    assert!(same > 110_000, "{same} ran the same");
}
