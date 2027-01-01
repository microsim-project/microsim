//! Microsim's AVRxt core against Microchip's simulator cores for the tinyAVR
//! 0-, 1- and 2-series: both run random programs, and after every instruction
//! the CPU state and the cycle count must agree. At the end, so must SRAM.
//!
//! The programs leave out what the two are known to differ in, which
//! `the_simulator_takes_longer_for_the_stack_pointer_and_sleep` and
//! `a_write_to_sram_leaves_the_simulators_window_open` have.

use microsim_avr::xt::bare::{Machine, RAM_END};
use microsim_loader::Segment;
use microsim_mchp::{Model, Space};

/// `rjmp .`
const HALT: u16 = 0xCFFF;

/// A chip with the bytes of its flash and its SRAM that the programs use. SRAM
/// ends at [`RAM_END`].
#[derive(Clone, Copy)]
struct Chip {
    name: &'static str,
    flash: u16,
    ram: u16,
    /// Where the simulator's debugger shows that SRAM.
    shown: u16,
}

/// One chip for each of Microchip's cores. DS40002204A, DS40002205A,
/// DS40002287A, DS40002288A and DS40002312A, tables 6-1 and 6-2, and
/// DS40002234B, tables 7-1 and 7-2.
///
/// Of the ATtiny3217, with 32 KB of flash and 2 KB of SRAM, only 8 KB and 512
/// bytes are compared. Its simulator acts as a chip of that size: it wraps the
/// program counter, reads zeros from the flash above and mirrors the SRAM. Only
/// its debugger's interface has the whole memories.
const CHIPS: [Chip; 6] = [
    Chip { name: "ATtiny1614", flash: 0x4000, ram: 0x800, shown: 0x3800 },
    Chip { name: "ATtiny1606", flash: 0x4000, ram: 0x400, shown: 0x3C00 },
    Chip { name: "ATtiny3217", flash: 0x2000, ram: 0x200, shown: 0x3800 },
    Chip { name: "ATtiny416", flash: 0x1000, ram: 0x100, shown: 0x3F00 },
    Chip { name: "ATtiny817", flash: 0x2000, ram: 0x200, shown: 0x3E00 },
    Chip { name: "ATtiny1627", flash: 0x4000, ram: 0x800, shown: 0x3800 },
];

impl Chip {
    fn ram_start(self) -> u16 {
        RAM_END - (self.ram - 1)
    }
}

/// Random numbers that are the same in each run, by Marsaglia's xorshift32, for
/// a program of a chip.
struct Random {
    state: u32,
    chip: Chip,
}

impl Random {
    fn next(&mut self) -> u32 {
        self.state ^= self.state << 13;
        self.state ^= self.state >> 17;
        self.state ^= self.state << 5;
        self.state
    }

    /// A number below `end`.
    fn below(&mut self, end: u16) -> u16 {
        (self.next() >> 8) as u16 % end
    }

    fn pick(&mut self, of: &[u16]) -> u16 {
        of[usize::from(self.below(of.len() as u16))]
    }
}

fn ldi(d: u16, k: u8) -> u16 {
    let k = u16::from(k);
    0xE000 | (k & 0xF0) << 4 | (d - 16) << 4 | (k & 0x0F)
}

/// OUT to an address of the core's.
fn out(addr: u16, r: u16) -> u16 {
    0xB800 | (addr & 0x30) << 5 | r << 4 | (addr & 0x0F)
}

/// Load the pointer whose low register is `low` with `addr`.
fn point(low: u16, addr: u16) -> [u16; 2] {
    let [l, h] = addr.to_le_bytes();
    [ldi(low, l), ldi(low + 1, h)]
}

/// An address in SRAM, from which 63 bytes on is still below the stack.
fn random_sram(random: &mut Random) -> u16 {
    let Chip { ram, .. } = random.chip;
    let stack = if ram < 0x200 { ram / 4 } else { ram / 2 };
    random.chip.ram_start() + 8 + random.below(ram - stack - 8 - 64)
}

/// An address to load from: SRAM, or flash in the data space.
fn random_source(random: &mut Random) -> u16 {
    match random.below(3) {
        0 => 0x8000 + random.below(0x200),
        _ => random_sram(random),
    }
}

/// Append a random instruction with what it needs before it.
fn instruction_push(program: &mut Vec<u16>, random: &mut Random) {
    match random.below(16) {
        kind @ 0..=7 => register_instruction_push(program, random, kind),
        kind @ 8..=12 => memory_instruction_push(program, random, kind),
        kind => flow_instruction_push(program, random, kind),
    }
}

/// Append an instruction on registers alone, of the kinds up to 7.
fn register_instruction_push(program: &mut Vec<u16>, random: &mut Random, kind: u16) {
    match kind {
        0..=3 => {
            // CPC, SBC, ADD, CP, SUB, ADC, AND, EOR, OR, MOV, MUL
            let bases = [
                0x0400, 0x0800, 0x0C00, 0x1400, 0x1800, 0x1C00, 0x2000, 0x2400, 0x2800, 0x2C00,
                0x9C00,
            ];
            let base = random.pick(&bases);
            program.push(base | random.below(0x400));
        }
        // MOVW, MULS, and MULSU, FMUL, FMULS and FMULSU
        4 => program.push(random.pick(&[0x0100, 0x0200, 0x0300]) | random.below(0x100)),
        5 => {
            // CPI, SBCI, SUBI, ORI, ANDI, LDI
            let base = random.pick(&[0x3000, 0x4000, 0x5000, 0x6000, 0x7000, 0xE000]);
            program.push(base | random.below(0x1000));
        }
        6 => {
            // COM, NEG, SWAP, INC, ASR, LSR, ROR, DEC
            let kind = random.pick(&[0, 1, 2, 3, 5, 6, 7, 10]);
            program.push(0x9400 | random.below(32) << 4 | kind);
        }
        // BSET and BCLR, ADIW and SBIW, and BLD and BST
        _ => program.push(match random.below(3) {
            0 => 0x9408 | random.below(16) << 4,
            1 => 0x9600 | random.below(0x200),
            _ => 0xF800 | random.below(0x400) & !0x8,
        }),
    }
}

/// Append an instruction that reads or writes memory, of the kinds 8 to 12.
fn memory_instruction_push(program: &mut Vec<u16>, random: &mut Random, kind: u16) {
    match kind {
        8 => {
            // LD and ST through X, Y and Z, from and to registers that are no
            // pointers
            let (pointer, kind) = random_mode(random);
            let load = random.below(2) == 0;
            let addr = if load { random_source(random) } else { random_sram(random) };
            program.extend(point(pointer, addr));
            let base = if load { 0x9000 } else { 0x9200 };
            program.push(base | random.below(26) << 4 | kind);
        }
        9 => {
            // LDD and STD through Y and Z
            let load = random.below(2) == 0;
            let addr = if load { random_source(random) } else { random_sram(random) };
            let y = random.below(2);
            program.extend(point(30 - 2 * y, addr));
            let q = random.below(64);
            let base = if load { 0x8000 } else { 0x8200 } | y << 3;
            let q = (q & 7) | (q & 0x18) << 7 | (q & 0x20) << 8;
            program.push(base | q | random.below(32) << 4);
        }
        10 => {
            // LDS and STS
            let d = random.below(32) << 4;
            let load = random.below(2) == 0;
            program.extend(if load {
                [0x9000 | d, random_source(random)]
            } else {
                [0x9200 | d, random_sram(random)]
            });
        }
        11 => {
            // LPM
            program.extend(point(30, random.below(random.chip.flash)));
            let d = random.below(30) << 4;
            program.push(random.pick(&[0x95C8, 0x9004 | d, 0x9005 | d]));
        }
        _ => {
            // PUSH, and POP of what it pushed
            let registers = [random.below(32), random.below(32)];
            program.extend(registers.map(|r| 0x920F | r << 4));
            program.extend(registers.map(|r| 0x900F | (31 - r) << 4));
        }
    }
}

/// Append a skip, a jump, a return, or an access to a register of the CPU, of
/// the kinds from 13.
fn flow_instruction_push(program: &mut Vec<u16>, random: &mut Random, kind: u16) {
    match kind {
        13 => {
            // CPSE, SBRC and SBRS, over an instruction of one word or two
            let base = random.pick(&[0x1000, 0xFC00, 0xFE00]);
            let operands = random.below(if base == 0x1000 { 0x400 } else { 0x200 });
            let operands = if base == 0x1000 { operands } else { operands & !0x8 };
            program.push(base | operands);
            let d = random.below(32) << 4;
            if random.below(2) == 0 {
                program.push(0x9403 | d); // INC
            } else {
                program.extend([0x9000 | d, random_source(random)]); // LDS
            }
        }
        14 => {
            // BRBS and BRBC, RJMP, JMP, RCALL, CALL, ICALL and IJMP, each over
            // up to two NOPs
            let over = random.below(3);
            let here = program.len() as u16;
            match random.below(7) {
                0 | 1 => program.push(0xF000 | random.below(2) << 10 | over << 3 | random.below(8)),
                2 => program.push(0xC000 | over),
                3 => program.push(0xD000 | over),
                4 => program.extend([0x940C, here + 2 + over]),
                5 => program.extend([0x940E, here + 2 + over]),
                _ => {
                    program.extend(point(30, here + 3 + over));
                    program.push(random.pick(&[0x9409, 0x9509]));
                }
            }
            program.extend(std::iter::repeat_n(0, over.into()));
        }
        _ => match random.below(4) {
            0 => {
                // RET and RETI to the next instruction
                let [low, high] = (program.len() as u16 + 5).to_le_bytes();
                program.extend([ldi(16, low), 0x930F, ldi(17, high), 0x931F]);
                program.push(random.pick(&[0x9508, 0x9518]));
            }
            // IN from SREG, SPL and SPH, and OUT to SREG, with I too
            1 => program.push((0xB60D + random.below(3)) | random.below(32) << 4),
            2 => program.push(out(0x3F, random.below(32))),
            _ => {
                // A signature to CCP, and how long CCP reads as open
                program.extend([ldi(18, random.pick(&[0x9D, 0xD8, 0x12]) as u8), out(0x34, 18)]);
                program.extend([0xB744, 0, 0xB754, 0xB764, 0xB774]);
            }
        },
    }
}

/// The low register of a pointer, and what a load or store through it that may
/// change it has as its low nibble.
fn random_mode(random: &mut Random) -> (u16, u16) {
    match random.below(7) {
        0 => (30, 1),
        1 => (30, 2),
        2 => (28, 9),
        3 => (28, 10),
        4 => (26, 12),
        5 => (26, 13),
        _ => (26, 14),
    }
}

#[derive(Debug, PartialEq, Eq)]
struct State {
    pc: u32,
    cycle: u64,
    sp: u16,
    sreg: u8,
    r: [u8; 32],
}

/// `chip` on both sides with `program`, before its first instruction.
fn both(chip: Chip, program: &[u16]) -> (Machine, Model) {
    let data: Vec<u8> = program.iter().flat_map(|word| word.to_le_bytes()).collect();
    let mut model = Model::new(chip.name).unwrap();
    // The rest of flash is erased.
    let mut flash = data.clone();
    flash.resize(chip.flash.into(), 0xFF);
    model.flash_load(0, &flash);
    model.reset();
    let mut machine = Machine::new(chip.flash.into(), chip.ram.into());
    machine.load(&[Segment { addr: 0, data }]).unwrap();
    (machine, model)
}

fn ours(machine: &Machine) -> State {
    let cpu = &machine.cpu;
    State { pc: cpu.pc, cycle: cpu.cycles, sp: cpu.sp, sreg: cpu.sreg, r: cpu.r }
}

/// The state of `model`, whose count of cycles was `start` after the reset.
/// That is 1, and 2 on the ATtiny1627.
fn theirs(model: &Model, start: u64) -> State {
    State {
        pc: model.pc(),
        cycle: model.cycles() - start,
        sp: model.sp(),
        sreg: model.sreg(),
        r: model.registers(),
    }
}

/// Run `program` on `chip` on both sides, comparing after every instruction.
fn compare(chip: Chip, program: &[u16]) {
    let (mut machine, mut model) = both(chip, program);
    let start = model.cycles();
    let mut before = ours(&machine);
    loop {
        let (a, b) = (ours(&machine), theirs(&model, start));
        let opcode = program[before.pc as usize];
        assert!(
            a == b,
            "{}: {opcode:04x}\nbefore:    {before:02x?}\nmicrosim:  {a:02x?}\nmicrochip: {b:02x?}",
            chip.name
        );
        if program[a.pc as usize] == HALT {
            break;
        }
        before = a;
        machine.step().unwrap_or_else(|fault| panic!("{fault}\nafter {before:02x?}"));
        model.step();
    }
    // The debugger of the ATtiny1627 has the even bytes alone, one after the
    // other.
    let step = if chip.name == "ATtiny1627" { 2 } else { 1 };
    for offset in (0..chip.ram).step_by(step) {
        let addr = chip.ram_start() + offset;
        let theirs = model.peek(Space::Data, (chip.shown + offset / step as u16).into());
        assert_eq!(machine.mem.peek(addr), Some(theirs), "{}: SRAM at {addr:#06x}", chip.name);
    }
}

fn random_programs_run_alike(chip: Chip) {
    for seed in [1, 2, 3] {
        let mut random = Random { state: 0x9E37_79B9_u32.wrapping_mul(seed), chip };
        let mut program: Vec<u16> = (16..32).map(|d| ldi(d, random.next() as u8)).collect();
        let words = usize::from(chip.flash) / 2;
        while program.len() < words - words / 32 {
            instruction_push(&mut program, &mut random);
        }
        program.push(HALT);
        compare(chip, &program);
    }
}

#[test]
fn random_programs_run_alike_on_the_attiny1614() {
    random_programs_run_alike(CHIPS[0]);
}

#[test]
fn random_programs_run_alike_on_the_attiny1606() {
    random_programs_run_alike(CHIPS[1]);
}

#[test]
fn random_programs_run_alike_on_the_attiny3217() {
    random_programs_run_alike(CHIPS[2]);
}

#[test]
fn random_programs_run_alike_on_the_attiny416() {
    random_programs_run_alike(CHIPS[3]);
}

#[test]
fn random_programs_run_alike_on_the_attiny817() {
    random_programs_run_alike(CHIPS[4]);
}

#[test]
fn random_programs_run_alike_on_the_attiny1627() {
    random_programs_run_alike(CHIPS[5]);
}

/// The cycles of each instruction of `program` on both sides of the ATtiny1614,
/// ours first.
fn cycles(program: &[u16], steps: usize) -> [Vec<u64>; 2] {
    let (mut machine, mut model) = both(CHIPS[0], program);
    let mut cycles = [Vec::new(), Vec::new()];
    for _ in 0..steps {
        let before = (machine.cpu.cycles, model.cycles());
        machine.step().unwrap();
        model.step();
        cycles[0].push(machine.cpu.cycles - before.0);
        cycles[1].push(model.cycles() - before.1);
    }
    cycles
}

/// DS40002198B sections 6.84 and 6.108 give OUT and SLEEP 1 cycle.
#[test]
fn the_simulator_takes_longer_for_the_stack_pointer_and_sleep() {
    let program = [ldi(16, 0x3F), out(0x3E, 16), out(0x3D, 16), 0x9588, HALT];
    assert_eq!(cycles(&program, 4), [[1, 1, 1, 1], [1, 2, 2, 2]]);
}

/// A store to 0x00 to 0x3F takes one more cycle than to SRAM, and one that
/// changes I another.
#[test]
fn stores_to_the_lowest_addresses_take_a_cycle_more() {
    let mut program = vec![ldi(16, 0x80)];
    program.extend(point(30, 0x3F));
    // st Z, r16 twice; std Z+0, r1; sts 0x3F, r16; sts 0x3F, r16
    program.extend([0x8300, 0x8300, 0x8210, 0x9300, 0x3F, 0x9300, 0x3F, HALT]);
    let [ours, theirs] = cycles(&program, 8);
    assert_eq!(ours, [1, 1, 1, 3, 2, 3, 4, 3]);
    assert_eq!(ours, theirs);
}

/// DS40002204A section 8.5.7.1 has a write to data memory end the time in
/// which a protected change is enabled, and the simulator has not. Ours counts
/// on as the simulator does, and [`Protection::Doubtful`] tells the chip.
///
/// [`Protection::Doubtful`]: microsim_avr::xt::Protection::Doubtful
#[test]
fn a_write_to_sram_leaves_the_simulators_window_open() {
    let program =
        [ldi(16, 0xD8), out(0x34, 16), 0x9300, 0x3800, 0xB744, 0xB754, 0xB764, 0xB774, HALT];
    compare(CHIPS[0], &program);
}

/// DS40002312A and DS40002318A, tables 7-2, have the vector number 28 for
/// USART0_DRE, and for chips whose vectors are one word each the program
/// address 0x17. Of the chips with 8 KB of flash the number is right, and of
/// those with less the address.
#[test]
fn the_simulator_has_the_vectors_where_the_descriptions_have_them() {
    for (name, flash, expected) in [
        ("ATtiny202", 0x800, 23),
        ("ATtiny204", 0x800, 23),
        ("ATtiny402", 0x1000, 23),
        ("ATtiny404", 0x1000, 23),
        ("ATtiny406", 0x1000, 23),
        ("ATtiny804", 0x2000, 28),
        ("ATtiny806", 0x2000, 28),
        ("ATtiny807", 0x2000, 28),
        ("ATtiny1607", 0x4000, 2 * 28),
    ] {
        const START: usize = 0x80;
        let mut program = vec![HALT; START];
        program[0] = 0xC000 | (START as u16 - 1);
        // USART0.CTRLA: DREIE. Then SEI.
        program.extend([ldi(16, 0x20), 0x9300, 0x0805, 0x9478, HALT]);
        let chip = Chip { name, flash, ram: 0x80, shown: 0x3F80 };
        let (_, mut model) = both(chip, &program);
        let vector = (0..20).find_map(|_| {
            model.step();
            (1..START as u32).contains(&model.pc()).then(|| model.pc())
        });
        assert_eq!(vector, Some(expected), "{name}");
    }
}
