//! Differential tests against Unicorn: both emulators single-step the same
//! firmware, and the CPU state must agree after every instruction.
//!
//! Unicorn does not count cycles, so these check instruction semantics only.
//!
//! These need the tracer in `tools/unicorn-trace` (see its Makefile), so
//! they are ignored by default. Run them with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.

use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use microsim_arm::bare::{BareCore, FLASH_BASE, FLASH_SIZE, Machine, RAM_BASE, RAM_SIZE};
use microsim_arm::{Cpu, Size, v7m, v8m};
use microsim_core::ComponentFault;
use microsim_loader::{EM_ARM, Segment, elf_parse};

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

/// EPSR's IT bits in xPSR (DDI 0403E.e B1.4.2 table B1-2).
const IT_BITS: u32 = 0x0600_FC00;

fn tracer() -> PathBuf {
    let path = match std::env::var_os("UNICORN_TRACE") {
        Some(path) => PathBuf::from(path),
        None => Path::new(ROOT).join("../tools/unicorn-trace/unicorn-trace"),
    };
    assert!(
        path.exists(),
        "{} not found; run `make -C tools/unicorn-trace` in the repository root",
        path.display()
    );
    path
}

/// The state both emulators report: r0 to r15, the flags, the IT bits, both
/// stack pointers, PRIMASK and CONTROL.
#[derive(Debug, PartialEq, Eq)]
struct State {
    r: [u32; 16],
    flags: u32,
    /// EPSR's IT bits, in their places in xPSR.
    it: u32,
    msp: u32,
    psp: u32,
    primask: u32,
    control: u32,
}

/// A core that Unicorn can be compared against.
trait Traced: BareCore {
    /// The tracer's option for Unicorn's model of the core.
    const UNICORN: &[&str];

    fn machine() -> Machine<Self>
    where
        Self: Sized;

    fn state(&self) -> State;

    /// Set the machine up after reset as Unicorn's model of the core is.
    fn after_reset(_machine: &mut Machine<Self>)
    where
        Self: Sized,
    {
    }
}

impl Traced for Cpu {
    const UNICORN: &[&str] = &[];

    fn machine() -> Machine<Cpu> {
        Machine::new()
    }

    fn state(&self) -> State {
        let mut r = [0; 16];
        r[..13].copy_from_slice(&self.r);
        r[13] = self.sp();
        r[14] = self.lr;
        r[15] = self.pc;
        State {
            r,
            flags: self.apsr,
            it: 0,
            msp: self.msp(),
            psp: self.psp(),
            primask: u32::from(self.primask),
            control: self.control(),
        }
    }
}

impl Traced for v7m::Cpu {
    const UNICORN: &[&str] = &["--cortex-m4"];

    fn machine() -> Machine<v7m::Cpu> {
        Machine::cortex_m4()
    }

    /// Unicorn has no System Control Space, and its FPU may be used from
    /// reset: CPACR permits it here too.
    fn after_reset(machine: &mut Machine<v7m::Cpu>) {
        machine.cpu.scs.write(0xD88, Size::Word, 0x00F0_0000, 0, 0).unwrap();
    }

    fn state(&self) -> State {
        let mut r = [0; 16];
        r[..13].copy_from_slice(&self.r);
        r[13] = self.sp();
        r[14] = self.lr;
        r[15] = self.pc;
        State {
            r,
            flags: self.apsr,
            it: self.xpsr() & IT_BITS,
            msp: self.msp(),
            psp: self.psp(),
            primask: u32::from(self.primask),
            control: self.control(),
        }
    }
}

impl Traced for v8m::Cpu {
    const UNICORN: &[&str] = &["--cortex-m33"];

    fn machine() -> Machine<v8m::Cpu> {
        Machine::cortex_m33()
    }

    /// As for the ARMv7-M core. Unicorn takes no reset either, which sets LR
    /// to 0xFFFF_FFFF (DDI 0553B.z, TakeReset()): there it starts as zero.
    fn after_reset(machine: &mut Machine<v8m::Cpu>) {
        machine.cpu.scs.write(0xD88, Size::Word, 0x00F0_0000, 0, 0).unwrap();
        machine.cpu.lr = 0;
    }

    fn state(&self) -> State {
        let mut r = [0; 16];
        r[..13].copy_from_slice(&self.r);
        r[13] = self.sp();
        r[14] = self.lr;
        r[15] = self.pc;
        State {
            r,
            flags: self.apsr,
            it: self.xpsr() & IT_BITS,
            msp: self.msp(),
            psp: self.psp(),
            primask: u32::from(self.primask),
            control: self.control(),
        }
    }
}

/// Run a flash image in Unicorn and on the bare machine side by side, on
/// core `C`. Returns the number of instructions compared.
fn compare<C: Traced>(name: &str, image: &[u8]) -> u64 {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("unicorn-{name}.bin"));
    std::fs::write(&path, image).unwrap();
    let mut machine = C::machine();
    machine.load(&[Segment { addr: FLASH_BASE, data: image.to_vec() }]).unwrap();
    machine.reset().unwrap();
    C::after_reset(&mut machine);

    let mut child = Command::new(tracer())
        .args(C::UNICORN)
        .arg(&path)
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()
        .unwrap();
    let mut trace = BufReader::with_capacity(1 << 20, child.stdout.take().unwrap());

    let mut steps = 0u64;
    loop {
        let mut tag = [0u8; 1];
        trace.read_exact(&mut tag).unwrap_or_else(|e| panic!("{name}: trace ended early: {e}"));
        let mut word = || {
            let mut bytes = [0u8; 4];
            trace.read_exact(&mut bytes).unwrap();
            u32::from_le_bytes(bytes)
        };
        match tag[0] {
            1 => {}
            2 => break,
            3 => {
                let (error, pc) = (word(), word());
                panic!("{name}: step {steps}: Unicorn stopped with error {error} at {pc:#010x}");
            }
            _ => panic!("{name}: corrupt trace"),
        }
        let mut r = [0; 16];
        r.iter_mut().for_each(|r| *r = word());
        let xpsr = word();
        let want = State {
            r,
            // N, Z, C, V, Q and GE.
            flags: xpsr & 0xF80F_0000,
            it: xpsr & IT_BITS,
            msp: word(),
            psp: word(),
            primask: word(),
            control: word(),
        };
        assert_eq!(
            xpsr & 0x07F0_FFFF & !IT_BITS,
            1 << 24,
            "{name}: step {steps}: Unicorn left Thread mode or Thumb state"
        );

        let pc = machine.cpu.pc();
        let opcode = machine.mem.peek(pc, Size::Half).unwrap();
        let before = machine.cpu.state();
        let got = step(&mut machine, &want).unwrap_or_else(|fault| {
            panic!(
                "{name}: step {steps}: microsim faulted where Unicorn continued: {fault}\nbefore: {before:08x?}"
            )
        });
        assert!(
            got == want,
            "{name}: step {steps}: opcode {opcode:#06x} at {pc:#010x} disagrees\n\
             before:   {before:08x?}\n\
             microsim: {got:08x?}\n\
             unicorn:  {want:08x?}",
        );
        steps += 1;
    }

    let mut ram = vec![0u8; RAM_SIZE as usize];
    trace.read_exact(&mut ram).unwrap();
    for (i, &want) in ram.iter().enumerate() {
        let addr = RAM_BASE + i as u32;
        assert_eq!(
            machine.mem.peek(addr, Size::Byte),
            Some(u32::from(want)),
            "{name}: RAM differs at {addr:#010x} after {steps} steps"
        );
    }
    assert!(child.wait().unwrap().success());
    steps
}

/// Step the machine as far as Unicorn's step, to `want`. Unicorn runs an IT
/// instruction and its whole block as one step, so microsim's steps catch up
/// to the end of the block.
fn step<C: Traced>(machine: &mut Machine<C>, want: &State) -> Result<State, ComponentFault> {
    loop {
        machine.step()?;
        let got = machine.cpu.state();
        if got.it == 0 || want.it != 0 {
            return Ok(got);
        }
    }
}

/// The flash image of an ELF file.
fn flash_image(name: &str) -> Vec<u8> {
    let elf = std::fs::read(Path::new(ROOT).join("tests/firmware").join(name)).unwrap();
    let mut image = vec![0xFF; FLASH_SIZE as usize];
    for segment in elf_parse(&elf, EM_ARM).unwrap() {
        let start = (segment.addr - FLASH_BASE) as usize;
        image[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    image
}

#[test]
#[ignore = "needs the Unicorn tracer"]
fn every_instruction_form_runs_as_on_unicorn() {
    assert!(compare::<Cpu>("instr", &flash_image("instr.elf")) > 300);
}

#[test]
#[ignore = "needs the Unicorn tracer"]
fn the_unoptimised_arithmetic_program_runs_as_on_unicorn() {
    assert!(compare::<Cpu>("arith-O0", &flash_image("arith-O0.elf")) > 1_000_000);
}

#[test]
#[ignore = "needs the Unicorn tracer"]
fn the_arithmetic_program_optimised_for_size_runs_as_on_unicorn() {
    assert!(compare::<Cpu>("arith-Os", &flash_image("arith-Os.elf")) > 500_000);
}

#[test]
#[ignore = "needs the Unicorn tracer"]
fn the_arithmetic_program_optimised_for_speed_runs_as_on_unicorn() {
    assert!(compare::<Cpu>("arith-O2", &flash_image("arith-O2.elf")) > 1_000_000);
}

// ---- random instruction streams ----

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
    fn below(&mut self, n: u32) -> u16 {
        (self.next() % n) as u16
    }
    /// A register the program may overwrite: r0 to r5.
    fn dest(&mut self) -> u16 {
        self.below(6)
    }
    /// Any low register, to read.
    fn low(&mut self) -> u16 {
        self.below(8)
    }
    /// A nonempty register list from the bits in `allowed`.
    fn list(&mut self, allowed: u16) -> u16 {
        loop {
            let list = self.next() as u16 & allowed;
            if list != 0 {
                return list;
            }
        }
    }
}

/// The base of the scratch area in RAM that random loads and stores use.
const BASE: u32 = 0x2000_0400;

enum Item {
    /// Instructions emitted as one unit, which branches never split.
    Code(Vec<u16>),
    /// A branch over the next `skip` items: conditional (`Some(cond)`),
    /// unconditional (`None`), or BL.
    Branch {
        cond: Option<u16>,
        skip: usize,
    },
    Call {
        skip: usize,
    },
    /// An IT instruction and the block it makes conditional.
    It(Vec<u16>),
    /// CBZ, or CBNZ if `nonzero`, on register `reg`, over the next `skip`
    /// items.
    Cbz {
        nonzero: bool,
        reg: u16,
        skip: usize,
    },
    /// B.W over the next `skip` items, conditional (`Some(cond)`) or not.
    WideBranch {
        cond: Option<u16>,
        skip: usize,
    },
}

impl Item {
    fn halfwords(&self) -> usize {
        match self {
            Item::Code(code) | Item::It(code) => code.len(),
            Item::Branch { .. } | Item::Cbz { .. } => 1,
            Item::Call { .. } | Item::WideBranch { .. } => 2,
        }
    }
}

/// One random instruction, or a short unit of them.
///
/// Registers r0 to r5 take results. r6 holds the base of a scratch area in
/// RAM and r7 a small aligned offset into it, so every load and store is
/// aligned and in RAM; r8 keeps a copy of the base to restore r6 after LDM
/// and STM. r9 to r12 take results of the high-register forms. The stack
/// pointer starts in the middle of RAM and drifts with unbalanced pushes,
/// pops and SP adjustments.
fn random_item(rng: &mut Rng) -> Item {
    let (d, m, n) = (rng.dest(), rng.low(), rng.low());
    let high_dest = |rng: &mut Rng| if rng.below(2) == 0 { rng.dest() } else { 9 + rng.below(4) };
    let any_reg = |rng: &mut Rng| rng.below(13);
    let one = |op: u16| Item::Code(vec![op]);
    match rng.below(64) {
        // Shifts by an immediate, adds and subtracts.
        0..=5 => one((rng.below(3) << 11) | (rng.below(32) << 6) | (m << 3) | d),
        6..=9 => one(0x1800 | (rng.below(4) << 9) | (rng.low() << 6) | (m << 3) | d),
        10..=15 => match rng.below(4) {
            1 => one(0x2800 | (n << 8) | rng.below(256)), // CMP
            op => one(0x2000 | (op << 11) | (d << 8) | rng.below(256)),
        },
        // The register-register group: TST, CMP and CMN do not write Rdn,
        // the others write only r0 to r5.
        16..=27 => {
            let op = rng.below(16);
            let rdn = if matches!(op, 8 | 10 | 11) { n } else { d };
            one(0x4000 | (op << 6) | (m << 3) | rdn)
        }
        // High registers.
        28 => {
            let rd = high_dest(rng);
            one(0x4400 | ((rd & 8) << 4) | (any_reg(rng) << 3) | (rd & 7))
        }
        29 => {
            let rd = high_dest(rng);
            let rm = if rng.below(8) == 0 { 13 } else { any_reg(rng) };
            one(0x4600 | ((rd & 8) << 4) | (rm << 3) | (rd & 7))
        }
        30 => {
            let (rn, rm) = loop {
                let (rn, rm) = (any_reg(rng), if rng.below(8) == 0 { 13 } else { any_reg(rng) });
                if rn >= 8 || rm >= 8 {
                    break (rn, rm);
                }
            };
            one(0x4500 | ((rn & 8) << 4) | (rm << 3) | (rn & 7))
        }
        // Extends and byte reversals.
        31 => one(0xB200 | (rng.below(4) << 6) | (m << 3) | d),
        32 => one(0xBA00 | ([0, 1, 3][rng.below(3) as usize] << 6) | (m << 3) | d),
        // Loads and stores with an immediate offset from r6.
        33..=38 => {
            let imm = rng.below(32);
            let (base, load) = (rng.below(6), rng.below(2));
            let t = if load == 1 { d } else { m };
            match base {
                0 | 1 => one(0x6000 | (load << 11) | (imm << 6) | (6 << 3) | t),
                2 | 3 => one(0x7000 | (load << 11) | (imm << 6) | (6 << 3) | t),
                _ => one(0x8000 | (load << 11) | (imm << 6) | (6 << 3) | t),
            }
        }
        // Register offset: r6 + r7.
        39..=41 => {
            let op = rng.below(8);
            let t = if op < 3 { m } else { d };
            one(0x5000 | (op << 9) | (7 << 6) | (6 << 3) | t)
        }
        // SP-relative.
        42 => {
            let imm = rng.below(64);
            if rng.below(2) == 0 {
                one(0x9000 | (m << 8) | imm)
            } else {
                one(0x9800 | (d << 8) | imm)
            }
        }
        43 => one(0xA800 | (d << 8) | rng.below(256)),
        44 => one(0xB000 | (rng.below(2) << 7) | rng.below(8)),
        // Stack.
        45 => one(0xB400 | (rng.below(2) << 8) | rng.list(0xFF)),
        46 => one(0xBC00 | rng.list(0x3F)),
        // STM and LDM through r6, then restore it.
        47 => Item::Code(vec![0xC000 | (6 << 8) | rng.list(0xBF), 0x4646]),
        48 => Item::Code(vec![0xC800 | (6 << 8) | rng.list(0x3F), 0x4646]),
        // Branches forward.
        49..=52 => Item::Branch { cond: Some(rng.below(14)), skip: 1 + rng.below(3) as usize },
        53 => Item::Branch { cond: None, skip: 1 + rng.below(3) as usize },
        54 => Item::Call { skip: rng.below(3) as usize },
        // Special registers.
        55 => Item::Code(vec![0xF380 | any_reg(rng), 0x8800]),
        56 => {
            let sysm = [0, 1, 2, 3, 5, 6, 7, 8, 9, 16, 20][rng.below(11) as usize];
            Item::Code(vec![0xF3EF, 0x8000 | (d << 8) | sysm])
        }
        57 => Item::Code(vec![0xF380 | any_reg(rng), 0x8810]), // MSR PRIMASK
        58 => one([0xB662, 0xB672][rng.below(2) as usize]),    // CPSIE, CPSID
        59 => one([0xBF00, 0xBF10, 0xBF40][rng.below(3) as usize]), // NOP, YIELD, SEV
        60 => Item::Code(vec![0xF3BF, [0x8F4F, 0x8F5F, 0x8F6F][rng.below(3) as usize]]), // barriers
        // ADR.
        61 => one(0xA000 | (d << 8) | rng.below(256)),
        _ => one(0x4340 | (m << 3) | d), // MULS
    }
}

/// A random IT block: IT with a random condition and mask, then the
/// instructions it makes conditional, from those [`random_item`] makes that
/// an IT block allows, other than branches.
fn random_it_block(rng: &mut Rng) -> Item {
    let firstcond = rng.below(14);
    let mask = 1 + rng.below(15);
    let mut code = vec![0xBF00 | firstcond << 4 | mask];
    for _ in 0..4 - mask.trailing_zeros() {
        loop {
            let Item::Code(halfwords) = random_item(rng) else { continue };
            let op = halfwords[0];
            let allowed = match halfwords.len() {
                // Not MOVS Rd, Rm, CPS, or a hint: Unicorn ends a YIELD with
                // an error, which the tracer only forgives outside a block.
                1 => op >> 6 != 0 && op & 0xFFEC != 0xB660 && op >> 8 != 0xBF,
                // 32-bit data processing with an immediate, and MRS, but not
                // the barriers or MSR. Unicorn ends a run of translated code
                // at those, and then reports xPSR without the IT bits in the
                // middle of a block. Nor STM or LDM and the MOV after them.
                _ => {
                    op >> 11 == 0b11110 && halfwords[1] >> 15 == 0
                        || op >> 9 == 0b111_0101
                        || op >> 8 == 0xFA
                        || op >> 8 == 0xFB
                        || op == 0xF3EF
                }
            };
            if allowed {
                code.extend(halfwords);
                break;
            }
        }
    }
    Item::It(code)
}

/// A random 32-bit data-processing instruction with an immediate, of those
/// in DDI 0403E.e tables A5-10 and A5-12, with registers and fields that
/// the architecture allows.
fn random_immediate(rng: &mut Rng) -> Item {
    let d = rng.dest();
    // Any register but SP and PC to read, or SP for ADD and SUB.
    let n = rng.below(13);
    let mut imm12 = rng.below(1 << 12);
    // A replicated pattern of zero is UNPREDICTABLE.
    if imm12 >> 10 == 0 && imm12 >> 8 & 3 != 0 && imm12 & 0xFF == 0 {
        imm12 |= 1;
    }
    let i = imm12 >> 11;
    let low = (imm12 >> 8 & 7) << 12 | imm12 & 0xFF;
    let s = rng.below(2);
    let ops: [u16; 10] = [0, 1, 2, 3, 4, 8, 10, 11, 13, 14];
    let instruction = match rng.below(10) {
        // Modified immediates, with Rd PC for the compares.
        0..=4 => {
            let op = ops[rng.below(10) as usize];
            let compare = s == 1 && matches!(op, 0 | 4 | 8 | 13) && rng.below(4) == 0;
            let d = if compare { 15 } else { d };
            let n = if matches!(op, 2 | 3) && rng.below(4) == 0 { 15 } else { n };
            [0xF000 | i << 10 | op << 5 | s << 4 | n, low | d << 8]
        }
        // ADDW and SUBW, with ADR for Rn PC.
        5 => {
            let n = if rng.below(4) == 0 { 15 } else { n };
            [0xF200 | i << 10 | [0, 0b01010][rng.below(2) as usize] << 4 | n, low | d << 8]
        }
        // MOVW and MOVT.
        6 => {
            let op = [0b00100, 0b01100][rng.below(2) as usize];
            [0xF200 | i << 10 | op << 4 | rng.below(16), low | d << 8]
        }
        // SSAT and USAT, LSL or ASR by 1 to 31.
        7 => {
            let op = [0b10000, 0b11000][rng.below(2) as usize] | rng.below(2) << 1;
            let imm5 = if op & 2 != 0 { 1 + rng.below(31) } else { rng.below(32) };
            let sat = rng.below(32);
            [0xF200 | op << 4 | n, (imm5 >> 2) << 12 | d << 8 | (imm5 & 3) << 6 | sat]
        }
        // SBFX and UBFX.
        8 => {
            let lsb = rng.below(32);
            let widthm1 = rng.below(u32::from(32 - lsb));
            let op = [0b10100, 0b11100][rng.below(2) as usize];
            [0xF200 | op << 4 | n, (lsb >> 2) << 12 | d << 8 | (lsb & 3) << 6 | widthm1]
        }
        // BFI, and BFC for Rn PC.
        _ => {
            let lsb = rng.below(32);
            let msb = lsb + rng.below(u32::from(32 - lsb));
            let n = if rng.below(4) == 0 { 15 } else { n };
            [0xF360 | n, (lsb >> 2) << 12 | d << 8 | (lsb & 3) << 6 | msb]
        }
    };
    Item::Code(instruction.to_vec())
}

/// A random 32-bit data-processing instruction with registers, of those in
/// DDI 0403E.e tables A5-22, A5-24 and A5-27, with registers and fields
/// that the architecture allows.
fn random_register(rng: &mut Rng) -> Item {
    let d = rng.dest();
    let (n, m) = (rng.below(13), rng.below(13));
    let instruction = match rng.below(4) {
        // Shifted register, with Rd PC for the compares and Rn PC for the
        // moves and shifts.
        0 | 1 => {
            let ops: [u16; 10] = [0, 1, 2, 3, 4, 8, 10, 11, 13, 14];
            let op = ops[rng.below(10) as usize];
            let s = rng.below(2);
            let compare = s == 1 && matches!(op, 0 | 4 | 8 | 13) && rng.below(4) == 0;
            let d = if compare { 15 } else { d };
            let n = if matches!(op, 2 | 3) && rng.below(2) == 0 { 15 } else { n };
            let (kind, imm5) = (rng.below(4), rng.below(32));
            [
                0xEA00 | op << 5 | s << 4 | n,
                (imm5 >> 2) << 12 | d << 8 | (imm5 & 3) << 6 | kind << 4 | m,
            ]
        }
        // Shifts by a register.
        2 => [0xFA00 | rng.below(8) << 4 | n, 0xF000 | d << 8 | m],
        // SXTH, UXTH, SXTB and UXTB with a rotation, or REV, REV16, RBIT,
        // REVSH and CLZ.
        _ => match rng.below(2) {
            0 => {
                let a = [0, 1, 4, 5][rng.below(4) as usize];
                [0xFA0F | a << 4, 0xF080 | d << 8 | rng.below(4) << 4 | m]
            }
            _ => {
                let (a, b) = [(9, 8), (9, 9), (9, 10), (9, 11), (11, 8)][rng.below(5) as usize];
                [0xFA00 | a << 4 | m, 0xF000 | d << 8 | b << 4 | m]
            }
        },
    };
    Item::Code(instruction.to_vec())
}

/// A random multiply or divide, of those in DDI 0403E.e tables A5-28 and
/// A5-29, with registers that the architecture allows.
fn random_multiply(rng: &mut Rng) -> Item {
    let (n, m) = (rng.below(13), rng.below(13));
    let instruction = match rng.below(3) {
        // MUL, MLA and MLS.
        0 => {
            let a = if rng.below(3) == 0 { 15 } else { rng.below(13) };
            let mls = u16::from(a != 15 && rng.below(2) == 0);
            [0xFB00 | n, a << 12 | rng.dest() << 8 | mls << 4 | m]
        }
        // SMULL, UMULL, SMLAL and UMLAL, into two different registers.
        1 => {
            let op = [0, 2, 4, 6][rng.below(4) as usize];
            let lo = rng.dest();
            let hi = (lo + 1 + rng.below(5)) % 6;
            [0xFB80 | op << 4 | n, lo << 12 | hi << 8 | m]
        }
        // SDIV and UDIV.
        _ => [0xFB90 | rng.below(2) << 5 | n, 0xF0F0 | rng.dest() << 8 | m],
    };
    Item::Code(instruction.to_vec())
}

/// A random 32-bit load or store, of those in DDI 0403E.e tables A5-16 to
/// A5-21, through r6 and r7 as [`random_item`] keeps them, or relative to
/// the PC. Writeback to r6 is undone from r8. Single loads and stores may
/// be unaligned.
fn random_load_store(rng: &mut Rng) -> Item {
    // Registers to load into: r0 to r5 and r9 to r12.
    let dest = |rng: &mut Rng| if rng.below(3) == 0 { 9 + rng.below(4) } else { rng.dest() };
    // Registers to store: any but r6, which may be written back.
    let source = |rng: &mut Rng| [0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12][rng.below(12) as usize];
    let restore = 0x4646;
    match rng.below(8) {
        // Single loads and stores, with an immediate offset, a register
        // offset, writeback, or as unprivileged code: byte, halfword and
        // word, signed for the byte and halfword loads.
        0..=3 => {
            let load = rng.below(3) != 0;
            let size = rng.below(3);
            let sign = u16::from(load && size != 2 && rng.below(2) == 0);
            let t = if load { dest(rng) } else { source(rng) };
            // A quarter of the offsets leave the access unaligned.
            let offset = |rng: &mut Rng| match rng.below(4) {
                0 => rng.below(256),
                _ => rng.below(64) << size,
            };
            let imm8 = offset(rng);
            let op1 = 0xF800 | sign << 8 | size << 5 | u16::from(load) << 4 | 6;
            match rng.below(5) {
                0 => Item::Code(vec![op1 | 0x80, t << 12 | offset(rng)]),
                1 => Item::Code(vec![op1, t << 12 | 0xC00 | imm8]),
                2 => Item::Code(vec![op1, t << 12 | rng.below(4) << 4 | 7]),
                3 => Item::Code(vec![op1, t << 12 | 0xE00 | imm8]),
                // P:U:W with W set.
                _ => {
                    let puw = [0b001, 0b011, 0b101, 0b111][rng.below(4) as usize];
                    Item::Code(vec![op1, t << 12 | 0x800 | puw << 8 | imm8, restore])
                }
            }
        }
        // Loads relative to the PC, and preloads.
        4 => match rng.below(3) {
            0 => Item::Code(vec![0xF8DF, dest(rng) << 12 | rng.below(64) << 2]),
            1 => Item::Code(vec![0xF8DF ^ 0x80, dest(rng) << 12 | rng.below(16) << 2]),
            _ => Item::Code(vec![0xF896 | rng.below(2) << 8, 0xF000 | rng.below(256)]),
        },
        // LDRD and STRD, indexed or not, with or without writeback.
        5 => {
            let load = rng.below(2) == 1;
            let (t, t2) = loop {
                let pick = |rng: &mut Rng| if load { dest(rng) } else { source(rng) };
                let (t, t2) = (pick(rng), pick(rng));
                if t != t2 || !load {
                    break (t, t2);
                }
            };
            let (pu, w) = [(0b10, 0), (0b11, 0), (0b10, 1), (0b11, 1), (0b01, 1), (0b00, 1)]
                [rng.below(6) as usize];
            let op1 = 0xE840 | pu << 7 | w << 5 | u16::from(load) << 4 | 6;
            let mut code = vec![op1, t << 12 | t2 << 8 | rng.below(64)];
            if w == 1 {
                code.push(restore);
            }
            Item::Code(code)
        }
        // LDM and STM through r6, counting up or down.
        6 => {
            let (load, writeback) = (rng.below(2) == 1, rng.below(2));
            let list = loop {
                let list = rng.list(if load { 0x1E3F } else { 0x5FBF });
                if list.count_ones() >= 2 {
                    break list;
                }
            };
            let op1 = 0xE800 | (1 + rng.below(2)) << 7 | writeback << 5 | u16::from(load) << 4 | 6;
            Item::Code(vec![op1, list, restore])
        }
        // PUSH.W and POP.W.
        _ => {
            let load = rng.below(2) == 1;
            let list = loop {
                let list = rng.list(if load { 0x1E3F } else { 0x5FFF });
                if list.count_ones() >= 2 {
                    break list;
                }
            };
            Item::Code(vec![if load { 0xE8BD } else { 0xE92D }, list])
        }
    }
}

/// A random exclusive load or store through r6, CLREX, a 32-bit hint, or
/// an instruction that reads or clears BASEPRI or FAULTMASK, of those in
/// DDI 0403E.e tables A5-14, A5-15, A5-17 and B5-1.
fn random_exclusive_or_hint(rng: &mut Rng) -> Item {
    let d = rng.dest();
    let clrex = [0xF3BF, 0x8F2F];
    // LDREX, LDREXB or LDREXH into r0 to r5, and the STREX of the same
    // size, with its status in another of them.
    let size = rng.below(3);
    let ldrex = |t: u16, imm: u16| match size {
        0 => [0xE856, t << 12 | 0xF00 | imm],
        _ => [0xE8D6, t << 12 | 0xF4F | (size - 1) << 4],
    };
    let strex = |d: u16, t: u16, imm: u16| match size {
        0 => [0xE846, t << 12 | d << 8 | imm],
        _ => [0xE8C6, t << 12 | 0xF40 | (size - 1) << 4 | d],
    };
    let other = |rng: &mut Rng| (d + 1 + rng.below(5)) % 6;
    let (t, u) = (other(rng), other(rng));
    let imm = rng.below(16);
    match rng.below(6) {
        // A pair that succeeds, or a STREX after CLREX that fails, or an
        // LDREX that CLREX abandons: each leaves the monitor open.
        0 => Item::Code([ldrex(t, imm), strex(d, u, imm)].concat()),
        1 => Item::Code([clrex, strex(d, t, imm)].concat()),
        2 => Item::Code([ldrex(d, imm), clrex].concat()),
        // NOP.W and SEV.W.
        3 => Item::Code(vec![0xF3AF, 0x8000 | [0, 4][rng.below(2) as usize]]),
        // MRS of BASEPRI, BASEPRI_MAX and FAULTMASK.
        4 => Item::Code(vec![0xF3EF, 0x8000 | d << 8 | (17 + rng.below(3))]),
        // CPSIE f, and MSR of zero to BASEPRI and FAULTMASK.
        _ => match rng.below(3) {
            0 => Item::Code(vec![0xB661]),
            n => Item::Code(vec![0x2000 | d << 8, 0xF380 | d, 0x8800 | (16 + 2 * n - 1)]),
        },
    }
}

/// A random load-acquire or store-release through r6, exclusive or not, or
/// SG, of those in DDI 0553B.z section C2.4.
fn random_acquire_or_release(rng: &mut Rng) -> Item {
    let d = rng.dest();
    // LDAB, LDAH or LDA, and with bit 6 the exclusive forms.
    let size = 0xF8F | rng.below(3) << 4;
    let load = |t: u16| [0xE8D6, t << 12 | size];
    let store = |t: u16| [0xE8C6, t << 12 | size];
    let load_exclusive = |t: u16| [0xE8D6, t << 12 | size | 0x40];
    let store_exclusive = |d: u16, t: u16| [0xE8C6, t << 12 | size & 0xFF0 | 0x40 | d];
    let other = |rng: &mut Rng| (d + 1 + rng.below(5)) % 6;
    let (t, u) = (other(rng), other(rng));
    match rng.below(6) {
        0 | 1 => Item::Code(load(d).to_vec()),
        2 => Item::Code(store(t).to_vec()),
        // A pair that succeeds, and a store that fails after it.
        3 => Item::Code([load_exclusive(t), store_exclusive(d, u)].concat()),
        4 => {
            let pair = [load_exclusive(t), store_exclusive(d, u), store_exclusive(d, t)];
            Item::Code(pair.concat())
        }
        _ => Item::Code(vec![0xE97F, 0xE97F]),
    }
}

/// A random instruction of the DSP extension, of those in DDI 0403E.e
/// tables A5-12, A5-22 and A5-24 to A5-28, or a move of the GE bits.
fn random_dsp(rng: &mut Rng) -> Item {
    let d = rng.dest();
    let (n, m) = (rng.below(13), rng.below(13));
    let instruction = match rng.below(10) {
        // Parallel addition and subtraction, signed and unsigned, plain,
        // saturating and halving.
        0 | 1 => {
            let op1 = [0, 1, 2, 4, 5, 6][rng.below(6) as usize];
            let b = rng.below(2) << 2 | rng.below(3);
            [0xFA80 | op1 << 4 | n, 0xF000 | d << 8 | b << 4 | m]
        }
        // QADD, QDADD, QSUB, QDSUB and SEL.
        2 => match rng.below(5) {
            4 => [0xFAA0 | n, 0xF080 | d << 8 | m],
            op => [0xFA80 | n, 0xF080 | d << 8 | op << 4 | m],
        },
        // The extends that add, and SXTB16 and UXTB16.
        3 => {
            let a = rng.below(6);
            let n = if matches!(a, 2 | 3) && rng.below(3) == 0 { 15 } else { n };
            [0xFA00 | a << 4 | n, 0xF080 | d << 8 | rng.below(4) << 4 | m]
        }
        // PKHBT and PKHTB.
        4 => {
            let (imm5, tb) = (rng.below(32), rng.below(2));
            [0xEAC0 | n, (imm5 >> 2) << 12 | d << 8 | (imm5 & 3) << 6 | tb << 5 | m]
        }
        // SSAT16 and USAT16.
        5 => [0xF320 | rng.below(2) << 7 | n, d << 8 | rng.below(16)],
        // USAD8 and USADA8.
        6 => {
            let a = if rng.below(2) == 0 { 15 } else { rng.below(13) };
            [0xFB70 | n, a << 12 | d << 8 | m]
        }
        // The halfword, dual, word by halfword and most significant word
        // multiplies. SMMLS needs Ra.
        7 => {
            let op1 = 1 + rng.below(6);
            let op2 = if op1 == 1 { rng.below(4) } else { rng.below(2) };
            let a = if op1 != 6 && rng.below(2) == 0 { 15 } else { rng.below(13) };
            [0xFB00 | op1 << 4 | n, a << 12 | d << 8 | op2 << 4 | m]
        }
        // SMLAL<x><y>, SMLALD, SMLSLD and UMAAL, into two registers.
        8 => {
            let (op1, op2) = match rng.below(4) {
                0 => (4, 0b1000 | rng.below(4)),
                1 => (4, 0b1100 | rng.below(2)),
                2 => (5, 0b1100 | rng.below(2)),
                _ => (6, 0b0110),
            };
            let hi = (d + 1 + rng.below(5)) % 6;
            [0xFB80 | op1 << 4 | n, d << 12 | hi << 8 | op2 << 4 | m]
        }
        // MSR of the GE bits or of all of APSR, and MRS of APSR.
        _ => match rng.below(3) {
            0 => [0xF380 | n, 0x8400],
            1 => [0xF380 | n, 0x8C00],
            _ => [0xF3EF, 0x8000 | d << 8],
        },
    };
    Item::Code(instruction.to_vec())
}

/// A random transfer between the core and the FPU's registers, or a load
/// or store of them through r6 or the stack, of those in DDI 0403E.e
/// tables A6-7 to A6-9.
/// With `vmrs`, VMRS of FPSCR too, which only programs without the FPU's
/// data processing can compare: see [`random_fp_data_processing`].
fn random_fp(rng: &mut Rng, vmrs: bool) -> Item {
    let d = rng.dest();
    // Registers to move to the FPU: any but r6, which may be written back.
    let source = |rng: &mut Rng| [0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12][rng.below(12) as usize];
    let restore = 0x4646;
    let instruction = match rng.below(8) {
        // VMOV between a core register and an S register.
        0 => {
            let n = rng.below(32);
            let (to_core, t) = if rng.below(2) == 0 { (0, source(rng)) } else { (1, d) };
            vec![0xEE00 | to_core << 4 | n >> 1, t << 12 | 0x0A10 | (n & 1) << 7]
        }
        // VMOV between a core register and half of a D register.
        1 => {
            let (n, h) = (rng.below(16), rng.below(2));
            let (to_core, t) = if rng.below(2) == 0 { (0, source(rng)) } else { (1, d) };
            vec![0xEE00 | h << 5 | to_core << 4 | n, t << 12 | 0x0B10]
        }
        // VMOV between two core registers and two S registers or a D
        // register.
        2 => {
            let double = rng.below(2);
            let m = if double == 1 { rng.below(16) } else { rng.below(31) };
            let (vm, mbit) = if double == 1 { (m, 0) } else { (m >> 1, m & 1) };
            let (to_core, t, t2) = if rng.below(2) == 0 {
                (0, source(rng), source(rng))
            } else {
                (1, d, (d + 1 + rng.below(5)) % 6)
            };
            vec![0xEC40 | to_core << 4 | t2, t << 12 | 0x0A10 | double << 8 | mbit << 5 | vm]
        }
        // VMRS of FPSCR into a core register, or of its flags into APSR.
        3 if vmrs => vec![0xEEF1, if rng.below(2) == 0 { 0xFA10 } else { d << 12 | 0x0A10 }],
        3 => {
            let n = rng.below(32);
            vec![0xEE10 | n >> 1, d << 12 | 0x0A10 | (n & 1) << 7]
        }
        // VLDR and VSTR through r6.
        4 | 5 => {
            let (load, double) = (rng.below(2), rng.below(2));
            let (vd, dbit) = if double == 1 {
                (rng.below(16), 0)
            } else {
                let s = rng.below(32);
                (s >> 1, s & 1)
            };
            vec![0xED86 | dbit << 6 | load << 4, vd << 12 | 0x0A00 | double << 8 | rng.below(64)]
        }
        // VLDM and VSTM through r6, counting up with or without writeback,
        // or down with it, and VPUSH and VPOP.
        6 => {
            let (load, double) = (rng.below(2), rng.below(2));
            let (first, count) = if double == 1 {
                let count = 1 + rng.below(4);
                (rng.below(u32::from(17 - count)), count)
            } else {
                let count = 1 + rng.below(8);
                (rng.below(u32::from(33 - count)), count)
            };
            let (vd, dbit) = if double == 1 { (first, 0) } else { (first >> 1, first & 1) };
            let imm8 = if double == 1 { 2 * count } else { count };
            let (puw, n) = [(0b010, 6), (0b011, 6), (0b101, 6), (0b011, 13), (0b101, 13)]
                [rng.below(5) as usize];
            // VPOP is a load counting up, VPUSH a store counting down.
            let load = if n == 13 { u16::from(puw == 0b011) } else { load };
            let op1 = 0xEC00 | (puw >> 2) << 8 | (puw >> 1 & 1) << 7 | dbit << 6;
            let op1 = op1 | (puw & 1) << 5 | load << 4 | n;
            let mut code = vec![op1, vd << 12 | 0x0A00 | double << 8 | imm8];
            if n == 6 && puw & 1 == 1 {
                code.push(restore);
            }
            code
        }
        // VMOV of S registers to two core registers, then back from them.
        _ => {
            let m = rng.below(31);
            let t2 = (d + 1 + rng.below(5)) % 6;
            let (vm, mbit) = (m >> 1, m & 1);
            vec![0xEC50 | t2, d << 12 | 0x0A10 | mbit << 5 | vm]
        }
    };
    Item::Code(instruction)
}

/// MOVW and MOVT of `value` into `d`.
fn mov32(d: u16, value: u32) -> Vec<u16> {
    let half = |op: u16, imm: u16| {
        let (i, imm4, imm3, imm8) = (imm >> 11 & 1, imm >> 12, imm >> 8 & 7, imm & 0xFF);
        [op | i << 10 | imm4, imm3 << 12 | d << 8 | imm8]
    };
    let mut code = half(0xF240, value as u16).to_vec();
    code.extend(half(0xF2C0, (value >> 16) as u16));
    code
}

/// A single-precision value that is often at an edge: a zero, a denormal,
/// near the smallest or largest normal number, an infinity, a NaN, or a
/// small number with few bits set.
fn edge_value(rng: &mut Rng) -> u32 {
    let sign = u32::from(rng.below(2)) << 31;
    let exp = match rng.below(8) {
        0 => 0,
        1 => 0xFF,
        2 => u32::from(rng.below(4)),
        3 => 0xFB + u32::from(rng.below(4)),
        _ => 0x70 + u32::from(rng.below(0x20)),
    };
    let frac = match rng.below(4) {
        0 => u32::from(rng.below(4)),
        1 => 0x7F_FFFF - u32::from(rng.below(4)),
        2 => (rng.next() & 0x7F_FFFF) & !0xFFFF,
        _ => rng.next() & 0x7F_FFFF,
    };
    sign | exp << 23 | frac
}

/// A data-processing instruction of FPv4-SP on random S registers, then a
/// VMOV of its result to a core register (DDI 0403E.e A6.4 table A6-5), or
/// a VMOV of an edge value into an S register.
///
/// Unicorn's FPSCR reads as zero whatever VMSR or an operation writes to
/// it, so FPSCR keeps its controls from reset, and neither VCMP nor the
/// flags can be compared. The unit tests cover them.
fn random_fp_data_processing(rng: &mut Rng) -> Item {
    let s = |rng: &mut Rng| rng.below(32);
    let (sd, sn, sm) = (s(rng), s(rng), s(rng));
    let (vd, d) = (sd >> 1, sd & 1);
    let (vn, n) = (sn >> 1, sn & 1);
    let (vm, m) = (sm >> 1, sm & 1);
    let t = rng.dest();
    let read_back = [0xEE10 | vd, t << 12 | 0x0A10 | d << 7];
    let other = |opc2: u16, top: u16, low: u16, vm: u16| {
        [0xEEB0 | d << 6 | opc2, vd << 12 | 0x0A40 | top << 7 | low << 5 | vm]
    };
    let mut code = match rng.below(11) {
        // VMLA to VFMS: opc1 0x00 to 1x10, op either but for VDIV.
        0..=4 => {
            let opc1 =
                [0b0000, 0b0001, 0b0010, 0b0011, 0b1000, 0b1001, 0b1010][rng.below(7) as usize];
            let op = if opc1 == 0b1000 { 0 } else { rng.below(2) };
            let op1 = 0xEE00 | (opc1 & 0b1000) << 4 | d << 6 | (opc1 & 3) << 4 | vn;
            vec![op1, vd << 12 | 0x0A00 | n << 7 | op << 6 | m << 5 | vm]
        }
        // VMOV (immediate).
        5 => {
            let imm = rng.below(256);
            vec![0xEEB0 | d << 6 | imm >> 4, vd << 12 | 0x0A00 | imm & 0xF]
        }
        // VMOV (register), VABS, VNEG and VSQRT.
        6 => other(rng.below(2), rng.below(2), m, vm).to_vec(),
        // VCVTB and VCVTT.
        7 => other(0b0010 | rng.below(2), rng.below(2), m, vm).to_vec(),
        // VCVT and VCVTR between floating point and 32-bit integers.
        8 => {
            let opc2 = [0b1000, 0b1100, 0b1101][rng.below(3) as usize];
            other(opc2, rng.below(2), m, vm).to_vec()
        }
        // VCVT between floating point and fixed point, fraction bits within
        // the size.
        9 => {
            let opc2 = [0b1010, 0b1011, 0b1110, 0b1111][rng.below(4) as usize];
            let sx = rng.below(2);
            let bits = if sx == 1 { rng.below(32) } else { rng.below(17) };
            other(opc2, sx, bits & 1, bits >> 1).to_vec()
        }
        // A VMOV of an edge value into Sd.
        _ => {
            let mut code = mov32(t, edge_value(rng));
            code.extend([0xEE00 | vd, t << 12 | 0x0A10 | d << 7]);
            return Item::Code(code);
        }
    };
    code.extend(read_back);
    Item::Code(code)
}

/// A data-processing instruction that FPv5-SP adds, on random S registers,
/// then a VMOV of its result to a core register (DDI 0553B.z section
/// C2.3.1.1.3).
///
/// VRINTR and VRINTX take the rounding mode from FPSCR, which Unicorn keeps at
/// its reset value: see [`random_fp_data_processing`].
fn random_fpv5_data_processing(rng: &mut Rng) -> Item {
    let s = |rng: &mut Rng| rng.below(32);
    let (sd, sn, sm) = (s(rng), s(rng), s(rng));
    let (vd, d) = (sd >> 1, sd & 1);
    let op2 = vd << 12 | 0x0A00 | (sm & 1) << 5 | sm >> 1;
    let code = match rng.below(4) {
        // VSEL.
        0 => [0xFE00 | d << 6 | rng.below(4) << 4 | sn >> 1, op2 | (sn & 1) << 7],
        // VMAXNM and VMINNM.
        1 => [0xFE80 | d << 6 | sn >> 1, op2 | (sn & 1) << 7 | rng.below(2) << 6],
        // VRINTA to VRINTM, and VCVTA to VCVTM.
        2 => {
            let (convert, mode) = (rng.below(2), rng.below(4));
            let signed = convert & rng.below(2);
            [0xFEB8 | d << 6 | convert << 2 | mode, op2 | signed << 7 | 0x40]
        }
        // VRINTR, VRINTZ and VRINTX.
        _ => {
            let (opc2, top) = [(0b0110, 0), (0b0110, 1), (0b0111, 0)][rng.below(3) as usize];
            [0xEEB0 | d << 6 | opc2, op2 | top << 7 | 0x40]
        }
    };
    let read_back = [0xEE10 | vd, rng.dest() << 12 | 0x0A10 | d << 7];
    Item::Code([code, read_back].concat())
}

/// Write the halfwords of `value` as a word.
fn word(value: u32) -> [u16; 2] {
    [value as u16, (value >> 16) as u16]
}

/// A random program as a flash image, with a vector table, a prologue that
/// loads every register, and a branch to itself at the end.
fn random_program(seed: u64, instructions: usize) -> Vec<u8> {
    random_program_with(seed, instructions, random_item)
}

/// A random program as [`random_program`] makes, with ARMv7-M's IT blocks,
/// CBZ and CBNZ, 32-bit data processing, loads and stores, exclusives,
/// hints, the DSP extension, the FPU's data processing, transfers, loads and
/// stores, and wide branches among the instructions.
fn random_armv7m_program(seed: u64, instructions: usize) -> Vec<u8> {
    random_program_with(seed, instructions, |rng| match rng.below(16) {
        0 => random_fp_data_processing(rng),
        _ => random_armv7m_item(rng, false),
    })
}

/// A random program of mostly the FPU's data processing, with its transfers,
/// loads and stores, and some of everything else.
fn random_fpv4_program(seed: u64, instructions: usize) -> Vec<u8> {
    random_program_with(seed, instructions, |rng| match rng.below(8) {
        0..=4 => random_fp_data_processing(rng),
        5 => random_fp(rng, false),
        _ => random_armv7m_item(rng, false),
    })
}

/// A random program like [`random_armv7m_program`]'s, with the load-acquires
/// and store-releases of ARMv8-M.
fn random_armv8m_program(seed: u64, instructions: usize) -> Vec<u8> {
    random_program_with(seed, instructions, |rng| match rng.below(12) {
        0 => random_acquire_or_release(rng),
        _ => random_armv7m_item(rng, true),
    })
}

/// A random program of mostly the data processing of the Cortex-M33's FPU, as
/// [`random_fpv4_program`] makes for the Cortex-M4.
fn random_fpv5_program(seed: u64, instructions: usize) -> Vec<u8> {
    random_program_with(seed, instructions, |rng| match rng.below(8) {
        0 | 1 => random_fp_data_processing(rng),
        2..=4 => random_fpv5_data_processing(rng),
        5 => random_fp(rng, false),
        _ => random_armv7m_item(rng, false),
    })
}

/// One random item of ARMv7-M's, VMRS of FPSCR among them with `vmrs`.
fn random_armv7m_item(rng: &mut Rng, vmrs: bool) -> Item {
    match rng.below(32) {
        0 | 1 => random_it_block(rng),
        3..=7 => random_immediate(rng),
        9..=12 => random_register(rng),
        13 => random_multiply(rng),
        14..=17 => random_load_store(rng),
        18 => random_exclusive_or_hint(rng),
        19 | 20 => random_dsp(rng),
        21 | 22 => random_fp(rng, vmrs),
        8 => Item::WideBranch {
            cond: (rng.below(2) == 0).then(|| rng.below(14)),
            skip: 1 + rng.below(3) as usize,
        },
        2 => Item::Cbz {
            nonzero: rng.below(2) == 1,
            reg: rng.low(),
            skip: 1 + rng.below(3) as usize,
        },
        _ => random_item(rng),
    }
}

/// A random program from the items `item` makes.
fn random_program_with(
    seed: u64,
    instructions: usize,
    mut item: impl FnMut(&mut Rng) -> Item,
) -> Vec<u8> {
    let mut rng = Rng(seed);
    let mut code: Vec<u16> = Vec::new();
    code.extend(word(RAM_BASE + RAM_SIZE / 2)); // initial SP
    code.extend(word((FLASH_BASE + 0x10) | 1)); // reset, after a pad
    code.extend([0; 4]);

    // Prologue at 0x10: load r0-r7 from a literal pool, copy into r8-r12,
    // load r0-r5 again, then branch over the pool.
    let mut values: Vec<u32> = (0..14).map(|_| rng.next() << 16 | rng.next() & 0xFFFF).collect();
    values[6] = BASE;
    values[7] = 4 * u32::from(rng.below(32));
    let address = |code: &Vec<u16>| FLASH_BASE + 2 * code.len() as u32;
    let pool = FLASH_BASE + 0x10 + 2 * (8 + 5 + 6 + 1);
    for (i, reg) in (0..8u16).chain(0..6).enumerate() {
        let offset = (pool + 4 * i as u32 - ((address(&code) + 4) & !3)) / 4;
        code.push(0x4800 | (reg << 8) | offset as u16);
        if i == 7 {
            // r8 to r12 from r6, r0, r1, r2, r3: r8 must hold the base.
            code.extend([0x46B0, 0x4681, 0x468A, 0x4693, 0x469C]);
        }
    }
    let after_pool = pool + 4 * values.len() as u32;
    code.push(0xE000 | ((after_pool - (address(&code) + 4)) / 2) as u16);
    assert_eq!(address(&code), pool);
    for value in &values {
        code.extend(word(*value));
    }

    let items: Vec<Item> = (0..instructions).map(|_| item(&mut rng)).collect();
    for (i, item) in items.iter().enumerate() {
        let after =
            |skip: usize| -> usize { items[i + 1..].iter().take(skip).map(Item::halfwords).sum() };
        match *item {
            Item::Code(ref halfwords) | Item::It(ref halfwords) => code.extend(halfwords),
            // Offsets count from the instruction's address + 4. A branch at
            // the end skips nothing: offset -1, to the next instruction.
            Item::Branch { cond: Some(cond), skip } => {
                let offset = (after(skip) as u16).wrapping_sub(1) & 0xFF;
                code.push(0xD000 | (cond << 8) | offset);
            }
            Item::Branch { cond: None, skip } => {
                code.push(0xE000 | ((after(skip) as u16).wrapping_sub(1) & 0x7FF));
            }
            // CBZ only branches forward past the next halfword: with nothing
            // to skip, a NOP takes its place.
            Item::Cbz { nonzero, reg, skip } => match after(skip) as u16 {
                0 => code.push(0xBF00),
                after => {
                    let offset = 2 * (after - 1);
                    let (i, imm5) = (offset >> 6 & 1, offset >> 1 & 0x1F);
                    code.push(0xB100 | u16::from(nonzero) << 11 | i << 9 | imm5 << 3 | reg);
                }
            },
            // Encodings T3 and T4, forward: S, J1 and J2 are 0 for T3, and
            // J1 and J2 are 1 for T4.
            Item::WideBranch { cond, skip } => {
                let imm = 2 * after(skip) as u16;
                match cond {
                    Some(cond) => code.extend([0xF000 | cond << 6, 0x8000 | imm >> 1]),
                    None => code.extend([0xF000, 0xB800 | imm >> 1]),
                }
            }
            Item::Call { skip } => {
                let imm = 2 * after(skip) as u32;
                code.extend([
                    0xF000 | (imm >> 12 & 0x3FF) as u16,
                    0xF800 | (imm >> 1 & 0x7FF) as u16,
                ]);
            }
        }
    }
    // Landing pad for the last forward branches, then halt.
    code.extend([0xBF00; 8]);
    code.push(0xE7FE);
    code.iter().flat_map(|h| h.to_le_bytes()).collect()
}

#[test]
#[ignore = "needs the Unicorn tracer"]
#[expect(clippy::print_stdout, reason = "tells whoever runs the test how much it compared")]
fn random_instruction_streams_run_as_on_unicorn() {
    let mut total = 0;
    for seed in 1..=40u64 {
        let image = random_program(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15), 5_000);
        let steps = compare::<Cpu>(&format!("random-{seed}"), &image);
        assert!(steps > 3_000, "seed {seed} ended after only {steps} instructions");
        total += steps;
    }
    println!("compared {total} random instructions");
}

// ---- the ARMv7-M core, on the ARMv6-M programs ----

#[test]
#[ignore = "needs the Unicorn tracer"]
fn every_armv6m_instruction_form_runs_on_armv7m_as_on_unicorn() {
    assert!(compare::<v7m::Cpu>("instr-m4", &flash_image("instr.elf")) > 300);
}

#[test]
#[ignore = "needs the Unicorn tracer"]
fn the_armv6m_arithmetic_programs_run_on_armv7m_as_on_unicorn() {
    assert!(compare::<v7m::Cpu>("arith-O0-m4", &flash_image("arith-O0.elf")) > 1_000_000);
    assert!(compare::<v7m::Cpu>("arith-Os-m4", &flash_image("arith-Os.elf")) > 500_000);
    assert!(compare::<v7m::Cpu>("arith-O2-m4", &flash_image("arith-O2.elf")) > 1_000_000);
}

#[test]
#[ignore = "needs the Unicorn tracer"]
#[expect(clippy::print_stdout, reason = "tells whoever runs the test how much it compared")]
fn random_armv7m_instruction_streams_run_as_on_unicorn() {
    let mut total = 0;
    for seed in 1..=40u64 {
        let image = random_armv7m_program(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15), 5_000);
        let steps = compare::<v7m::Cpu>(&format!("random-m4-{seed}"), &image);
        assert!(steps > 3_000, "seed {seed} ended after only {steps} instructions");
        total += steps;
    }
    println!("compared {total} random instructions");
}

#[test]
#[ignore = "needs the Unicorn tracer"]
#[expect(clippy::print_stdout, reason = "tells whoever runs the test how much it compared")]
fn random_floating_point_streams_run_on_armv7m_as_on_unicorn() {
    let mut total = 0;
    for seed in 1..=40u64 {
        let image = random_fpv4_program(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15), 3_000);
        let steps = compare::<v7m::Cpu>(&format!("random-fpv4-{seed}"), &image);
        assert!(steps > 2_000, "seed {seed} ended after only {steps} instructions");
        total += steps;
    }
    println!("compared {total} random instructions");
}

// ---- the ARMv8-M core ----

#[test]
#[ignore = "needs the Unicorn tracer"]
fn every_armv6m_instruction_form_runs_on_armv8m_as_on_unicorn() {
    assert!(compare::<v8m::Cpu>("instr-m33", &flash_image("instr.elf")) > 300);
}

#[test]
#[ignore = "needs the Unicorn tracer"]
fn the_armv8m_arithmetic_programs_run_as_on_unicorn() {
    for name in ["arith-m33-O0", "arith-m33-Os", "arith-m33-O2"] {
        assert!(compare::<v8m::Cpu>(name, &flash_image(&format!("{name}.elf"))) > 200_000);
    }
}

#[test]
#[ignore = "needs the Unicorn tracer"]
#[expect(clippy::print_stdout, reason = "tells whoever runs the test how much it compared")]
fn random_instruction_streams_run_on_armv8m_as_on_unicorn() {
    let mut total = 0;
    for seed in 1..=40u64 {
        let image = random_armv8m_program(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15), 5_000);
        let steps = compare::<v8m::Cpu>(&format!("random-m33-{seed}"), &image);
        assert!(steps > 3_000, "seed {seed} ended after only {steps} instructions");
        total += steps;
    }
    println!("compared {total} random instructions");
}

#[test]
#[ignore = "needs the Unicorn tracer"]
#[expect(clippy::print_stdout, reason = "tells whoever runs the test how much it compared")]
fn random_floating_point_streams_run_on_armv8m_as_on_unicorn() {
    let mut total = 0;
    for seed in 1..=40u64 {
        let image = random_fpv5_program(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15), 3_000);
        let steps = compare::<v8m::Cpu>(&format!("random-fpv5-{seed}"), &image);
        assert!(steps > 2_000, "seed {seed} ended after only {steps} instructions");
        total += steps;
    }
    println!("compared {total} random instructions");
}
