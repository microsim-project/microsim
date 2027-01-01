//! Tests of the AVRxt core on its own, on a bus of flash, SRAM, one I/O
//! register and one of a non-volatile memory.
//!
//! What it computes is the classic core's, whose tests cover it.

use super::*;

/// An I/O register that the bus leaves to the test. DS40002204A table 7-1 has
/// PORTA there.
const PORT: u16 = 0x0400;
/// The first of the EEPROM. DS40002204A figure 6-1.
const EEPROM: u16 = 0x1400;
/// The last address of SRAM. DS40002204A figure 6-1.
const RAM_END: u16 = 0x3FFF;
const RAM_START: u16 = 0x3800;

struct Memory {
    flash: Vec<u16>,
    ram: Vec<Option<u8>>,
}

impl Bus for Memory {
    fn fetch(&mut self, word_addr: u32) -> Result<u16, ComponentFault> {
        let word = self.flash.get(word_addr as usize).copied();
        word.ok_or(ComponentFault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        Ok(match addr.checked_sub(RAM_START) {
            Some(offset) => self.ram[usize::from(offset)].map_or(Answer::Io, Answer::Now),
            None => Answer::Io,
        })
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        Ok(match addr.checked_sub(RAM_START) {
            Some(offset) => {
                self.ram[usize::from(offset)] = Some(value);
                Answer::Now(())
            }
            None => Answer::Io,
        })
    }

    fn is_nvm(&self, addr: u16) -> bool {
        addr == EEPROM
    }
}

/// A core and the memory that it runs from.
struct Bench {
    cpu: Cpu,
    mem: Memory,
}

impl Bench {
    /// A core with `program` at address 0, and NOPs after it.
    fn new(program: &[u16]) -> Bench {
        let mut flash = vec![0; 0x2000];
        flash[..program.len()].copy_from_slice(program);
        let config = Config {
            pc_mask: 0x1FFF,
            ram_start: RAM_START,
            ram_end: RAM_END,
            lost_writes: None,
            long_jumps: true,
        };
        let mem = Memory { flash, ram: vec![Some(0); 0x800] };
        Bench { cpu: Cpu::new(config), mem }
    }

    /// Start an instruction.
    fn step(&mut self) -> Step {
        self.cpu.step(&mut self.mem).unwrap()
    }

    /// Run an instruction, answering an access with 0.
    fn run(&mut self) -> Cycles {
        match self.step() {
            Step::Ran(cycles) => cycles,
            Step::Waiting { .. } => self.answer(0),
        }
    }

    /// Answer the access that the instruction waits for, which ends it.
    fn answer(&mut self, value: u8) -> Cycles {
        match self.cpu.resume(&mut self.mem, Ok(value)).unwrap() {
            Step::Ran(cycles) => cycles,
            step @ Step::Waiting { .. } => panic!("{step:?}"),
        }
    }

    fn fault(&mut self) -> ComponentFault {
        self.cpu.step(&mut self.mem).unwrap_err()
    }
}

/// The cycles of the first instruction of `program`, with Z, Y and X at
/// `pointer` and two bytes on the stack.
fn cycles_of(program: &[u16], pointer: u16) -> Cycles {
    let mut bench = Bench::new(program);
    for low in [X, Y, Z] {
        bench.cpu.reg16_set(low, pointer);
    }
    bench.cpu.sp -= 2;
    bench.run()
}

fn ldi(d: u16, k: u8) -> u16 {
    let k = u16::from(k);
    0xE000 | (k & 0xF0) << 4 | (d - 16) << 4 | (k & 0x0F)
}

fn out(addr: u16, r: u16) -> u16 {
    0xB800 | (addr & 0x30) << 5 | r << 4 | (addr & 0x0F)
}

fn input(d: u16, addr: u16) -> u16 {
    0xB000 | (addr & 0x30) << 5 | d << 4 | (addr & 0x0F)
}

const NOP: u16 = 0x0000;
const SEI: u16 = 0x9478;
const RET: u16 = 0x9508;
const SLEEP: u16 = 0x9588;
/// The signatures of DS40002204A section 8.7.1.
const SPM: u8 = 0x9D;
const IOREG: u8 = 0xD8;

/// DS40002198B chapter 6: the AVRxt rows of the tables of cycles, with a
/// 16-bit program counter, where they are not the classic core's.
#[test]
fn instructions_take_the_cycles_of_avrxt() {
    let table: &[(&str, &[u16], Cycles)] = &[
        ("CALL", &[0x940E, 0x0010], 3),
        ("RCALL", &[0xD010], 2),
        ("ICALL", &[0x9509], 2),
        ("RET", &[RET], 4),
        ("RETI", &[RETI], 4),
        ("JMP", &[0x940C, 0x0010], 3),
        ("RJMP", &[0xC010], 2),
        ("IJMP", &[0x9409], 2),
        ("PUSH", &[0x920F], 1),
        ("POP", &[0x900F], 2),
        ("LD Rd, X", &[0x900C], 2),
        ("LD Rd, X+", &[0x900D], 2),
        ("LD Rd, -X", &[0x900E], 2),
        ("LDD Rd, Y+1", &[0x8009], 2),
        ("LDS", &[0x9000, 0x3900], 3),
        ("ST X, Rr", &[0x920C], 1),
        ("ST X+, Rr", &[0x920D], 1),
        ("ST -X, Rr", &[0x920E], 1),
        ("STD Y+1, Rr", &[0x8209], 1),
        ("STS", &[0x9200, 0x3900], 2),
        ("LPM", &[0x95C8], 3),
        ("LPM Rd, Z", &[0x9004], 3),
        ("LPM Rd, Z+", &[0x9005], 3),
        ("SBI", &[0x9A00], 1),
        ("CBI", &[0x9800], 1),
        ("IN", &[0xB000], 1),
        ("OUT", &[0xB800], 1),
        ("ADIW", &[0x9600], 2),
        ("MUL", &[0x9C00], 2),
        ("WDR", &[0x95A8], 1),
        ("SLEEP", &[SLEEP], 1),
        ("NOP", &[NOP], 1),
        ("SBIS, no skip", &[0x9B00], 1),
        ("SBIC over one word", &[0x9900, NOP], 2),
        ("SBIC over two words", &[0x9900, 0x9000, 0x3900], 3),
        ("CPSE over two words", &[0x1000, 0x940C, 0], 3),
        ("SBRC over one word", &[0xFC00, NOP], 2),
        ("SBRS, no skip", &[0xFE00, NOP], 1),
        ("BRNE, taken", &[0xF401], 2),
        ("BREQ, not taken", &[0xF001], 1),
    ];
    for &(name, program, cycles) in table {
        assert_eq!(cycles_of(program, 0x3900), cycles, "{name}");
    }
}

/// DS40002198B section 6.66 note 2: "A minimum of one extra cycle must be
/// added when accessing NVM". Microchip's simulator adds one.
#[test]
fn an_access_to_non_volatile_memory_takes_one_more_cycle() {
    assert_eq!(cycles_of(&[0x900C], EEPROM), 3, "LD");
    assert_eq!(cycles_of(&[0x9000, EEPROM], 0), 4, "LDS");
    assert_eq!(cycles_of(&[0x920C], EEPROM), 2, "ST");
    assert_eq!(cycles_of(&[0x9200, EEPROM], 0), 3, "STS");
}

/// No document says so. Microchip's simulator does it.
#[test]
fn a_store_to_an_address_that_out_reaches_takes_one_more_cycle() {
    assert_eq!(cycles_of(&[0x920C], 0x3F), 2);
    assert_eq!(cycles_of(&[0x920C], 0x1C), 2);
    assert_eq!(cycles_of(&[0x920C], 0x40), 1);
    assert_eq!(cycles_of(&[0x9200, 0x1C], 0), 3);
    assert_eq!(cycles_of(&[0x900C], 0x1C), 2, "but not a load");
}

/// DS40002204A section 8.7.3: "Changing the I bit through the I/O register
/// results in a one-cycle Wait state on the access."
#[test]
fn a_change_of_i_through_sreg_takes_one_more_cycle() {
    let mut bench = Bench::new(&[out(SREG, 16), out(SREG, 16), out(SREG, 17), out(SREG, 18)]);
    (bench.cpu.r[16], bench.cpu.r[17], bench.cpu.r[18]) = (0x80, 0x81, 0x01);
    let cycles = [(); 4].map(|()| bench.run());
    assert_eq!((cycles, bench.cpu.sreg), ([2, 1, 1, 2], 0x01));
    let mut bench = Bench::new(&[SEI, 0x94F8]);
    assert_eq!([(); 2].map(|()| bench.run()), [1, 1], "SEI and CLI take no longer");
}

/// The cycles that accesses fall in, from Microchip's simulator.
#[test]
fn loads_read_in_their_last_cycle_and_stores_write_in_their_first() {
    let cycle = |program: &[u16], pointer| {
        let mut bench = Bench::new(program);
        bench.cpu.reg16_set(X, pointer);
        match bench.step() {
            Step::Waiting { cycle, .. } => cycle,
            step @ Step::Ran(_) => panic!("{step:?}"),
        }
    };
    assert_eq!(cycle(&[0x900C], PORT), 1, "LD");
    assert_eq!(cycle(&[0x9000, PORT], 0), 2, "LDS");
    assert_eq!(cycle(&[0xB000], 0), 0, "IN");
    assert_eq!(cycle(&[0x920C], PORT), 0, "ST");
    assert_eq!(cycle(&[0x9200, PORT], 0), 0, "STS");
    assert_eq!(cycle(&[0x920C], 0x0001), 1, "ST to a low address");
    assert_eq!(cycle(&[0xB800], 0), 0, "OUT");
    assert_eq!(cycle(&[0x9A00], 0), 0, "SBI");
}

/// DS40002204A section 6.4: "I/O registers within the address range 0x00 to
/// 0x1F are directly bit-accessible using the SBI and CBI instructions", and
/// they "will only operate on the specified bit".
#[test]
fn sbi_and_cbi_change_one_bit_at_the_address_they_name() {
    let mut bench = Bench::new(&[0x9AE3, 0x98FF, 0x99E2, 0x940C, 0x1234]);
    let sbi = Step::Waiting { cycle: 0, access: Access::WriteBit(0x1C, 3, true) };
    assert_eq!(bench.step(), sbi);
    bench.answer(0);
    let cbi = Step::Waiting { cycle: 0, access: Access::WriteBit(0x1F, 7, false) };
    assert_eq!(bench.step(), cbi);
    bench.answer(0);
    assert_eq!(bench.step(), Step::Waiting { cycle: 0, access: Access::Read(0x1C) });
    assert_eq!(bench.answer(0xFB), 3, "SBIC skips the JMP if bit 2 is clear");
    assert_eq!(bench.cpu.pc, 5);
}

/// DS40002204A section 6.2: the data space starts with the I/O registers.
/// Section 8.5.5: "The register file is located in a separate address space".
#[test]
fn the_registers_are_not_in_the_data_space() {
    let mut bench = Bench::new(&[0x9000, 0x0004]);
    assert_eq!(bench.step(), Step::Waiting { cycle: 2, access: Access::Read(0x0004) });
    bench.answer(0x5A);
    assert_eq!((bench.cpu.r[0], bench.cpu.r[4]), (0x5A, 0));
}

/// DS40002204A section 8.5.4: "the return address is automatically pushed on
/// the stack as a word pointer", its low byte first "at the higher address".
#[test]
fn a_call_pushes_the_word_address_after_it() {
    let mut bench = Bench::new(&[0x940E, 0x0123]);
    bench.mem.flash[0x123] = RET;
    bench.run();
    assert_eq!((bench.cpu.pc, bench.cpu.sp), (0x123, RAM_END - 2));
    assert_eq!(bench.mem.ram[0x7FE..], [Some(0x00), Some(0x02)]);
    bench.run();
    assert_eq!((bench.cpu.pc, bench.cpu.sp), (2, RAM_END));
}

/// DS40002204A section 8.7.2: SP "points to the highest internal SRAM address"
/// after a reset, and "Unused bits will always read as '0'".
#[test]
fn sp_starts_at_the_end_of_sram_and_has_the_bits_that_address_it() {
    let program = [input(0, SPL), input(1, SPH), ldi(16, 0xFF), out(SPH, 16), input(2, SPH)];
    let mut bench = Bench::new(&program);
    for _ in program {
        bench.run();
    }
    assert_eq!(bench.cpu.r[..3], [0xFF, 0x3F, 0x3F]);
}

/// DS40002204A section 8.5.4: SP "must be set to point above the SRAM start
/// address".
#[test]
fn a_stack_outside_sram_faults() {
    let outside = ComponentFault::Unmodelled { what: "a stack outside SRAM" };
    for (sp, op) in
        [(RAM_START - 1, 0x920F), (RAM_START, 0xD000), (RAM_END, 0x900F), (RAM_END - 1, RET)]
    {
        let mut bench = Bench::new(&[op]);
        bench.cpu.sp = sp;
        assert_eq!(bench.fault(), outside, "{op:#06x} with SP {sp:#06x}");
        assert_eq!(bench.cpu.pc, 0, "at the instruction");
    }
}

#[test]
fn a_return_to_an_address_that_nothing_wrote_faults() {
    let mut bench = Bench::new(&[RET]);
    bench.mem.ram.fill(None);
    bench.cpu.sp -= 2;
    let what = "a return to an address from SRAM that nothing has written";
    assert_eq!(bench.fault(), ComponentFault::Undefined { what });
}

/// DS40002198B appendix A: the ATtiny1614 has no "ELPM, EIJMP, EICALL, SPM,
/// SPM Z+".
#[test]
fn instructions_that_the_tinyavr_1_series_has_not_are_invalid() {
    for opcode in [0x95D8, 0x9006, 0x9007, 0x9419, 0x9519, 0x95E8, 0x95F8] {
        let mut bench = Bench::new(&[opcode]);
        assert_eq!(bench.fault(), ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() });
    }
}

/// DS40002198B sections 6.66 and 6.114: "The result of these combinations is
/// undefined".
#[test]
fn a_load_or_store_of_the_pointer_that_it_changes_is_unpredictable() {
    for opcode in [0x91AD, 0x93BE, 0x91E5] {
        let mut bench = Bench::new(&[opcode]);
        assert!(matches!(bench.fault(), ComponentFault::Unpredictable { pc: 0, .. }));
    }
}

/// DS40002204A section 8.7.3: I "is not cleared by hardware while entering an
/// Interrupt Service Routine (ISR) or set when the RETI instruction is
/// executed". Table 13-1: "Store PC to stack: Two cycles".
#[test]
fn an_interrupt_pushes_pc_in_two_cycles_and_leaves_i() {
    let mut bench = Bench::new(&[SEI, NOP]);
    bench.mem.flash[0x10] = RETI;
    bench.run();
    bench.run();
    assert!(bench.cpu.can_interrupt());
    let before = bench.cpu.cycles;
    assert_eq!(bench.cpu.interrupt(&mut bench.mem, 0x10), Ok(2));
    assert_eq!((bench.cpu.pc, bench.cpu.sp), (0x10, RAM_END - 2));
    assert_eq!((bench.cpu.cycles - before, bench.cpu.flag(flag::I)), (2, true));
    bench.cpu.sreg = 0;
    bench.run();
    assert_eq!((bench.cpu.pc, bench.cpu.flag(flag::I)), (2, false));
}

/// Whether an interrupt may be taken after each instruction of `program`,
/// once `r16` holds `value`, with interrupts enabled before it.
fn interruptible(program: &[u16], value: u8) -> Vec<bool> {
    let mut bench = Bench::new(&[&[SEI, ldi(16, value), NOP], program].concat());
    for _ in 0..3 {
        bench.run();
    }
    let mut after = Vec::new();
    while (bench.cpu.pc as usize) < 3 + program.len() {
        bench.run();
        after.push(bench.cpu.can_interrupt());
    }
    after
}

/// Of when an interrupt is taken, the documents have only the four
/// instructions. The rest is Microchip's simulator's.
#[test]
fn an_interrupt_waits_for_an_instruction_after_sei_and_reti() {
    let mut bench = Bench::new(&[SEI, NOP]);
    assert!(!bench.cpu.can_interrupt());
    bench.run();
    assert!(!bench.cpu.can_interrupt(), "after SEI");
    bench.run();
    assert!(bench.cpu.can_interrupt(), "after the next");

    let mut bench = Bench::new(&[ldi(16, 0x80), out(SREG, 16)]);
    bench.run();
    bench.run();
    assert!(bench.cpu.can_interrupt(), "but not after OUT, with its Wait state");

    let mut bench = Bench::new(&[SEI, RETI, NOP]);
    bench.cpu.sp -= 2;
    bench.mem.ram[0x7FF] = Some(2);
    bench.run();
    bench.run();
    assert_eq!((bench.cpu.pc, bench.cpu.can_interrupt()), (2, false), "after RETI");
    assert!(!bench.cpu.can_interrupt_non_maskable());
    bench.run();
    assert!(bench.cpu.can_interrupt(), "after the next");
}

/// DS40002204A section 8.7.1: "within the next four CPU instructions executed.
/// All interrupts are ignored during these cycles." Section 8.5.7.2 includes
/// "non-maskable interrupts".
#[test]
fn a_signature_in_ccp_keeps_interrupts_off_for_four_instructions() {
    for signature in [IOREG, SPM] {
        let after = interruptible(&[out(CCP, 16), NOP, NOP, NOP, NOP, NOP], signature);
        assert_eq!(after, [false, false, false, false, false, true]);
    }
    assert_eq!(interruptible(&[out(CCP, 16), NOP], 0x12), [true, true], "no signature");

    let mut bench = Bench::new(&[ldi(16, IOREG), out(CCP, 16)]);
    bench.run();
    bench.run();
    assert!(!bench.cpu.can_interrupt_non_maskable());
}

/// DS40002204A section 8.7.2: "a write to CPU.SPL will automatically disable
/// interrupts for the next four instructions or until the next I/O memory
/// write, whichever comes first".
#[test]
fn a_write_of_spl_keeps_interrupts_off_until_an_i_o_write() {
    let after = interruptible(&[out(SPL, 16), NOP, NOP, NOP, NOP, NOP], 0xF0);
    assert_eq!(after, [false, false, false, false, false, true]);
    let after = interruptible(&[out(SPL, 16), NOP, out(SPH, 17), NOP], 0xF0);
    assert_eq!(after, [false, false, true, true]);
}

/// What [`Cpu::protection`] says during each of the instructions after a write
/// of `signature` to CCP, the last of which is a store to the register after
/// PORT.
fn protection(signature: u8, between: &[u16]) -> Protection {
    let mut program = vec![ldi(16, signature), out(CCP, 16)];
    program.extend(between);
    program.extend([0x9200, PORT + 1]);
    let mut bench = Bench::new(&program);
    loop {
        match bench.step() {
            Step::Waiting { access: Access::Write(addr, _), .. } if addr == PORT + 1 => {
                return bench.cpu.protection();
            }
            Step::Waiting { .. } => {
                bench.answer(0);
            }
            Step::Ran(_) => {}
        }
    }
}

/// DS40002204A section 8.5.7.1: "Within four instructions, the software must
/// write the appropriate data to the protected register."
#[test]
fn a_protected_change_is_enabled_for_four_instructions() {
    assert_eq!(protection(IOREG, &[]), Protection::IoRegisters);
    assert_eq!(protection(SPM, &[]), Protection::SelfProgramming);
    assert_eq!(protection(IOREG, &[NOP; 3]), Protection::IoRegisters);
    assert_eq!(protection(IOREG, &[NOP; 4]), Protection::Closed);
    assert_eq!(protection(0x12, &[]), Protection::Closed, "no signature");
}

/// DS40002204A section 8.5.7.1: "The protected change is immediately disabled
/// if the CPU performs write operations to the I/O register or data memory, if
/// load or store accesses to Flash, NVMCTRL, or EEPROM are conducted, or if the
/// SLEEP instruction is executed."
#[test]
fn a_protected_change_is_disabled_by_an_i_o_write_an_nvm_access_and_sleep() {
    for (name, between) in [
        ("a write to PORT", &[0x9200, PORT][..]),
        ("OUT", &[out(0x1C, 0)]),
        ("SBI", &[0x9AE0]),
        ("a load from EEPROM", &[0x9000, EEPROM]),
        ("a store to EEPROM", &[0x9200, EEPROM]),
        ("LPM", &[0x9004]),
        ("SLEEP", &[SLEEP]),
        ("CCP itself", &[out(CCP, 1)]),
    ] {
        assert_eq!(protection(IOREG, between), Protection::Closed, "{name}");
    }
    assert_eq!(protection(IOREG, &[0x9000, PORT]), Protection::IoRegisters, "a load from PORT");
}

/// DS40002204A section 8.5.7.1 has a write to data memory disable the change.
/// Microchip's simulator leaves it enabled.
#[test]
fn a_write_to_sram_leaves_a_protected_change_doubtful() {
    assert_eq!(protection(IOREG, &[0x9200, 0x3900]), Protection::Doubtful);
    assert_eq!(protection(SPM, &[0x920F]), Protection::Doubtful, "PUSH");
}

/// DS40002204A section 8.7.1: CCP[0] or CCP[1] "will read as '1' as long as
/// the CCP feature is enabled", and "CCP[7:2] will always read as '0'".
#[test]
fn ccp_reads_which_change_is_enabled() {
    for (signature, reads) in [(IOREG, 1), (SPM, 2), (0xFF, 0)] {
        let reading = [16, 17, 18, 19, 20].map(|d| input(d, CCP));
        let mut bench = Bench::new(&[&[ldi(16, signature), out(CCP, 16)], &reading[..]].concat());
        for _ in 0..7 {
            bench.run();
        }
        assert_eq!(bench.cpu.r[16..21], [reads, reads, reads, reads, 0]);
    }
}

/// SLEEP sleeps if the chip answers so.
#[test]
fn sleep_and_wdr_are_the_chips() {
    let mut bench = Bench::new(&[0x95A8, SLEEP, SLEEP]);
    assert_eq!(bench.step(), Step::Waiting { cycle: 0, access: Access::WatchdogRestart });
    bench.answer(0);
    assert_eq!(bench.step(), Step::Waiting { cycle: 0, access: Access::Sleep });
    bench.answer(0);
    assert!(!bench.cpu.sleeping);
    bench.step();
    bench.answer(1);
    assert!(bench.cpu.sleeping);
}

#[test]
fn a_reset_starts_the_program_again_and_keeps_r0_to_r31() {
    let mut bench = Bench::new(&[ldi(16, IOREG), out(CCP, 16), SEI, 0x930F]);
    for _ in 0..4 {
        bench.run();
    }
    bench.cpu.reset();
    let cpu = &bench.cpu;
    assert_eq!((cpu.pc, cpu.sp, cpu.sreg, cpu.cycles), (0, RAM_END, 0, 4));
    assert_eq!((cpu.r[16], cpu.protection()), (IOREG, Protection::Closed));
    bench.cpu.power_on();
    assert_eq!((bench.cpu.r[16], bench.cpu.cycles), (0, 4));
}
