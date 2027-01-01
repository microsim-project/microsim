//! The QingKe V2A core against the Hazard3 core, one instruction at a time.
//!
//! The Hazard3 core runs RV32I and the C extension as riscv-arch-test and
//! Hazard3's RTL do. The QingKe runs the same instructions with half the
//! registers, so from the same state both must end in the same one.
//!
//! The two share their arithmetic and the decoder of the C extension. What this
//! compares is what they do with them. `arch_qingke` checks the whole.

use std::convert::Infallible;

use microsim_core::ComponentFault;
use microsim_riscv::{Answer, Cycles, Progress, Size, hazard3, qingke};

/// Where the instruction is. Traps enter at address 0.
const PC: u32 = 0x0001_0000;

/// A bus with one instruction, whose data is a function of the address, and
/// which records what is written.
struct Bench {
    op: u32,
    writes: Vec<(u32, Size, u32)>,
}

impl Bench {
    fn fetch(&self, addr: u32) -> u16 {
        match addr.wrapping_sub(PC) {
            0 => self.op as u16,
            2 => (self.op >> 16) as u16,
            // c.nop
            _ => 0x0001,
        }
    }

    fn read(addr: u32, size: Size) -> u32 {
        let word = (addr & !3).wrapping_mul(0x9E37_79B9) ^ 0x5A5A_C3C3;
        let value = word >> (8 * (addr & 3));
        match size {
            Size::Byte => value & 0xFF,
            Size::Half => value & 0xFFFF,
            Size::Word => value,
        }
    }
}

type Read = Result<Answer<u32, Infallible>, ComponentFault>;
type Write = Result<Answer<(), Infallible>, ComponentFault>;

impl hazard3::Bus for Bench {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        Ok(Answer::Now(Bench::fetch(self, addr)))
    }

    fn read(&mut self, addr: u32, size: Size, _: Cycles) -> Read {
        Ok(Answer::Now(Bench::read(addr, size)))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, _: Cycles) -> Write {
        self.writes.push((addr, size, value));
        Ok(Answer::Now(()))
    }

    fn reserve(&mut self, _: u32) -> bool {
        unreachable!("no exclusive accesses are run")
    }

    fn exclusive_write(&mut self, _: u32) -> hazard3::Exclusive {
        unreachable!("no exclusive accesses are run")
    }
}

impl qingke::Bus for Bench {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        Ok(Answer::Now(Bench::fetch(self, addr)))
    }

    fn read(&mut self, addr: u32, size: Size, _: Cycles) -> Read {
        Ok(Answer::Now(Bench::read(addr, size)))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, _: Cycles) -> Write {
        self.writes.push((addr, size, value));
        Ok(Answer::Now(()))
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

/// What an instruction did: whether it was legal, the PC, x0 to x15, and the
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

/// Run `op` on the QingKe and on the Hazard3, from the same registers.
fn outcomes(op: u32, rng: &mut Rng) -> (Outcome, Outcome) {
    // Half the addresses are aligned to a word, to run more loads and stores.
    let mask = if rng.next().is_multiple_of(2) { !3 } else { !0 };
    let x: Vec<u32> = (0..16).map(|n| if n == 0 { 0 } else { rng.value() & mask }).collect();

    let mut bench = Bench { op, writes: Vec::new() };
    let mut cpu =
        qingke::Cpu::new(qingke::Config { reset_vector: PC, vectors: 39, deep_sleep: false });
    x.iter().enumerate().for_each(|(n, value)| cpu.set_x(n, *value));
    let legal_ = legal(&cpu.step(&mut bench).unwrap());
    let x_after = (0..16).map(|n| cpu.x(n)).collect();
    let ours = Outcome { legal: legal_, pc: cpu.pc, x: x_after, writes: bench.writes };

    let mut bench = Bench { op, writes: Vec::new() };
    let config =
        hazard3::Config { reset_vector: PC, mtvec_reset: 0, hart_id: 0, irqs: 0, power_up: None };
    let mut cpu = hazard3::Cpu::new(config);
    x.iter().enumerate().for_each(|(n, value)| cpu.set_x(n, *value));
    let legal_ = legal(&cpu.step(&mut bench).unwrap());
    let x_after = (0..16).map(|n| cpu.x(n)).collect();
    let theirs = Outcome { legal: legal_, pc: cpu.pc, x: x_after, writes: bench.writes };
    (ours, theirs)
}

/// Every instruction of RV32I but FENCE and those of SYSTEM, with random
/// operands.
///
/// One that names a register from x16 is illegal on RV32E. RISC-V unprivileged
/// ISA 20191213, section 4.2 and chapter 24.
#[test]
fn the_base_instructions_do_as_on_hazard3() {
    /// The formats: whether the fields rd, rs1 and rs2 are registers.
    const U: [bool; 3] = [true, false, false];
    const I: [bool; 3] = [true, true, false];
    const S: [bool; 3] = [false, true, true];
    const R: [bool; 3] = [true, true, true];
    // The bits that name the instruction, and which those are.
    let mut patterns: Vec<(u32, u32, [bool; 3])> =
        vec![(0x37, 0x7F, U), (0x17, 0x7F, U), (0x6F, 0x7F, U), (0x67, 0x707F, I)];
    patterns.extend([0, 1, 4, 5, 6, 7].map(|f3| (f3 << 12 | 0x63, 0x707F, S)));
    patterns.extend([0, 1, 2, 4, 5].map(|f3| (f3 << 12 | 0x03, 0x707F, I)));
    patterns.extend([0, 1, 2].map(|f3| (f3 << 12 | 0x23, 0x707F, S)));
    patterns.extend([0, 2, 3, 4, 6, 7].map(|f3| (f3 << 12 | 0x13, 0x707F, I)));
    let shifts = [0x1013, 0x5013, 0x4000_5013];
    patterns.extend(shifts.map(|op| (op, 0xFE00_707F, I)));
    patterns.extend((0..8).map(|f3| (f3 << 12 | 0x33, 0xFE00_707F, R)));
    patterns.extend([0x4000_0033, 0x4000_5033].map(|op| (op, 0xFE00_707F, R)));
    assert_eq!(patterns.len(), 37);

    let mut rng = Rng(0x1234_5678);
    for (bits, mask, registers) in patterns {
        let mut ran = 0;
        for _ in 0..4000 {
            let op = rng.next() & !mask | bits;
            let fields = [op >> 7 & 0x1F, op >> 15 & 0x1F, op >> 20 & 0x1F];
            let exist = (0..3).all(|i| !registers[i] || fields[i] < 16);
            let (ours, theirs) = outcomes(op, &mut rng);
            if exist {
                assert_eq!(ours, theirs, "{op:#010x}");
                assert!(ours.legal, "{op:#010x}");
                ran += 1;
            } else {
                assert!(!ours.legal, "{op:#010x} names a register that RV32E does not have");
            }
        }
        assert!(ran > 300, "{bits:#010x} ran {ran} times");
    }
}

/// Whether Hazard3 has the 16-bit instruction `c` from an extension that the
/// QingKe does not have: Zcb or Zcmp.
///
/// Zc v1.0.3-1, sections 2 and 3.
fn zcb_or_zcmp(c: u16) -> bool {
    // Zcb's loads and stores are 100 in quadrant 0, and its other
    // instructions are where RV64 has C.SUBW and C.ADDW. Zcmp is 101 in
    // quadrant 2.
    c & 0xE003 == 0x8000 || c & 0xFC43 == 0x9C41 || c & 0xE003 == 0xA002
}

/// Whether `c` is one of XW, WCH's own instructions.
///
/// They are where C has the loads and stores of doubles, and some are where
/// Hazard3 has Zcb and Zcmp. Clang 23.1.8 assembles them so.
fn xw(c: u16) -> bool {
    c & 1 == 0 && c & 0x6000 == 0x2000 || c & 0xF803 == 0x8000
}

/// Whether `c` is C.ADDI4SPN with an immediate of zero, which is reserved.
///
/// Hazard3 runs it, other than the all-zero halfword. The QingKe core takes it
/// as illegal, as the ISA manual's 20191213 section 16.5 allows. No test on
/// hardware settles it yet.
fn addi4spn_of_zero(c: u16) -> bool {
    c & 0xFFE3 == 0
}

/// Every 16-bit instruction but those of XW, each from a few states.
#[test]
fn the_compressed_instructions_do_as_on_hazard3() {
    let mut rng = Rng(0x8765_4321);
    let (mut same, mut without) = (0, 0);
    for c in (0..=u16::MAX).filter(|c| c & 3 != 3 && !xw(*c)) {
        for _ in 0..4 {
            let (ours, theirs) = outcomes(u32::from(c), &mut rng);
            if ours.legal {
                assert_eq!(ours, theirs, "{c:#06x}");
                same += 1;
            } else if theirs.legal && !zcb_or_zcmp(c) && !addi4spn_of_zero(c) {
                // rd and rs2 are the only fields that can name x16 and up.
                let quadrant = c & 3;
                assert_ne!(quadrant, 0, "{c:#06x} is legal on Hazard3");
                let high = c >> 7 & 0x1F > 15 || quadrant == 2 && c >> 2 & 0x1F > 15;
                assert!(high, "{c:#06x} is legal on Hazard3");
                without += 1;
            }
        }
    }
    assert!(same > 80_000 && without > 20_000, "{same} ran the same, {without} lack a register");
}
