//! Tests of the core on its own, on a bus of plain memory. They cover what a
//! chip with a 22-bit program counter does differently, before any chip of
//! the crate has one.

use super::*;
use crate::ComponentFault;
use crate::alu::Z;

/// Flash of the ATmega2560, in words. DS40002211A section 8.1.
const FLASH_WORDS: u32 = 0x2_0000;
/// The last address of the ATmega2560's internal SRAM. DS40002211A figure 8-2.
const RAM_END: u16 = 0x21FF;

/// Memory the core reaches and nothing else: flash, and data memory up to
/// the end of internal SRAM.
struct Memory {
    flash: Vec<u16>,
    data: Vec<u8>,
    /// The accesses through the data space, with their cycles:
    /// [`Bus::data_space`].
    noted: Vec<(u16, Option<u8>, Cycles)>,
}

impl Bus for Memory {
    type Error = ComponentFault;

    fn fetch(&mut self, word_addr: u32) -> Result<u16, ComponentFault> {
        let word = self.flash.get(word_addr as usize).copied();
        word.ok_or(ComponentFault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16, _: Cycles) -> Result<u8, ComponentFault> {
        let byte = self.data.get(usize::from(addr)).copied();
        byte.ok_or(ComponentFault::BadDataAddress { addr: addr.into() })
    }

    fn write(&mut self, addr: u16, value: u8, _: Cycles) -> Result<(), ComponentFault> {
        let byte = self.data.get_mut(usize::from(addr));
        *byte.ok_or(ComponentFault::BadDataAddress { addr: addr.into() })? = value;
        Ok(())
    }

    fn data_space(
        &mut self,
        addr: u16,
        write: Option<u8>,
        cycle: Cycles,
    ) -> Result<(), ComponentFault> {
        self.noted.push((addr, write, cycle));
        Ok(())
    }

    fn bit_write(&mut self, _: u16, _: u8, _: bool, _: Cycles) -> Result<(), ComponentFault> {
        unreachable!("no test uses SBI or CBI")
    }

    fn report(&mut self, kind: FindingKind, _: Cycles) -> Result<(), ComponentFault> {
        panic!("{kind:?}")
    }

    fn sleep(&mut self) -> Result<bool, ComponentFault> {
        unreachable!("no test sleeps")
    }

    fn watchdog_restart(&mut self) -> Result<(), ComponentFault> {
        unreachable!("no test uses WDR")
    }
}

/// A core as the ATmega2560 has it, and memory with `program` in flash at
/// the word addresses given. EIND has EIND0 and RAMPZ RAMPZ1 and RAMPZ0,
/// DS40002211A chapter 33.
fn atmega2560(program: &[(u32, &[u16])]) -> (Cpu, Memory) {
    core(0x01, 0x03, program)
}

/// The ATmega2560's core with `eind_mask` for EIND and `rampz_mask` for
/// RAMPZ, as [`atmega2560`] has it otherwise.
fn core(eind_mask: u8, rampz_mask: u8, program: &[(u32, &[u16])]) -> (Cpu, Memory) {
    let config = Config {
        pc_mask: FLASH_WORDS - 1,
        sp_reset: RAM_END,
        ram_start: 0x200,
        reset_vector: 0,
        three_byte_pc: true,
        eind_mask,
        rampz_mask,
        multiply: true,
        long_jumps: true,
        sph: true,
    };
    let mut flash = vec![0; FLASH_WORDS as usize];
    for &(at, words) in program {
        let at = at as usize;
        flash[at..at + words.len()].copy_from_slice(words);
    }
    let memory = Memory { flash, data: vec![0; usize::from(RAM_END) + 1], noted: Vec::new() };
    (Cpu::new(config), memory)
}

/// CALL to a word address of up to 22 bits. DS40002198B section 6.32.
fn call(k: u32) -> [u16; 2] {
    let high = (k >> 16) as u16;
    [0x940E | ((high & 0x3E) << 3) | (high & 1), k as u16]
}

/// JMP to a word address of up to 22 bits. DS40002198B section 6.62.
fn jmp(k: u32) -> [u16; 2] {
    let [first, second] = call(k);
    [first & !0x0002, second]
}

/// LDI Rd, K for d from 16. DS40002198B section 6.69.
fn ldi(d: u16, k: u8) -> u16 {
    let k = u16::from(k);
    0xE000 | ((k & 0xF0) << 4) | ((d - 16) << 4) | (k & 0x0F)
}

/// OUT A, Rr. DS40002198B section 6.84.
fn out(a: u16, r: u16) -> u16 {
    0xB800 | ((a & 0x30) << 5) | (r << 4) | (a & 0x0F)
}

/// IN Rd, A. DS40002198B section 6.60.
fn input(d: u16, a: u16) -> u16 {
    0xB000 | ((a & 0x30) << 5) | (d << 4) | (a & 0x0F)
}

const RET: u16 = 0x9508;
const ICALL: u16 = 0x9509;
const IJMP: u16 = 0x9409;
const EICALL: u16 = 0x9519;
const EIJMP: u16 = 0x9419;
/// RCALL to the instruction after the next.
const RCALL_PLUS_ONE: u16 = 0xD001;

/// EIND's I/O address. DS40002211A section 7.6.2.
const EIND_IO: u16 = 0x3C;

/// The return address on the stack, from the top down.
fn stacked(memory: &Memory, sp: u16) -> [u8; 3] {
    let at = |offset: u16| memory.data[usize::from(sp + offset)];
    [at(1), at(2), at(3)]
}

/// A CALL pushes the return address as three bytes and takes 5 cycles.
///
/// DS40002211A section 7.6: the stack pointer "is decremented by ... three
/// for ATmega2560/2561 when the return address is pushed onto the Stack with
/// subroutine call or interrupt". Chapter 34 and DS40002198B table 6-32:
/// CALL takes 5 cycles with a 22-bit PC. The manual does not give the order
/// of the bytes. Low byte first, as with two bytes, leaves the high byte at
/// the top.
#[test]
fn a_call_pushes_a_three_byte_return_address_and_takes_five_cycles() {
    let (mut cpu, mut memory) = atmega2560(&[(0, &jmp(0x1_2344)), (0x1_2344, &call(0x1_8000))]);
    cpu.step(&mut memory).unwrap();
    assert_eq!(cpu.step(&mut memory), Ok(5));
    assert_eq!((cpu.pc, cpu.sp), (0x1_8000, RAM_END - 3));
    assert_eq!(stacked(&memory, cpu.sp), [0x01, 0x23, 0x46]);
}

/// JMP reaches all of the flash, in 3 cycles as with a 16-bit PC.
///
/// DS40002211A chapter 34 and DS40002198B table 6-62.
#[test]
fn a_jump_reaches_the_top_of_flash_in_three_cycles() {
    let (mut cpu, mut memory) = atmega2560(&[(0, &jmp(FLASH_WORDS - 1))]);
    assert_eq!(cpu.step(&mut memory), Ok(3));
    assert_eq!(cpu.pc, FLASH_WORDS - 1);
}

/// RCALL and ICALL push three bytes and take 4 cycles.
///
/// DS40002211A section 7.6, and chapter 34: RCALL and ICALL take 4 cycles,
/// as DS40002198B tables 6-87 and 6-58 give for a 22-bit PC.
#[test]
fn rcall_and_icall_push_three_bytes_and_take_four_cycles() {
    let (mut cpu, mut memory) = atmega2560(&[(0x1_0000, &[RCALL_PLUS_ONE])]);
    cpu.pc = 0x1_0000;
    assert_eq!(cpu.step(&mut memory), Ok(4));
    assert_eq!((cpu.pc, cpu.sp), (0x1_0002, RAM_END - 3));
    assert_eq!(stacked(&memory, cpu.sp), [0x01, 0x00, 0x01]);

    let program = [ldi(30, 0x34), ldi(31, 0x12), ICALL];
    let (mut cpu, mut memory) = atmega2560(&[(0, &program)]);
    cpu.step(&mut memory).unwrap();
    cpu.step(&mut memory).unwrap();
    assert_eq!(cpu.step(&mut memory), Ok(4));
    assert_eq!((cpu.pc, cpu.sp), (0x1234, RAM_END - 3));
    assert_eq!(stacked(&memory, cpu.sp), [0x00, 0x00, 0x03]);
}

/// RET and RETI pop the three bytes a call pushed and take 5 cycles.
///
/// DS40002211A section 7.6: the stack pointer "is incremented by ... three
/// for ATmega2560/2561 when data is popped from the Stack with return from
/// subroutine RET or return from interrupt RETI". Chapter 34 and DS40002198B
/// tables 6-88 and 6-89: 5 cycles with a 22-bit PC.
#[test]
fn ret_and_reti_pop_three_bytes_and_take_five_cycles() {
    for (op, name) in [(RET, "RET"), (RETI, "RETI")] {
        let program: &[(u32, &[u16])] = &[(0x1_2344, &call(0x40)), (0x40, &[op])];
        let (mut cpu, mut memory) = atmega2560(program);
        cpu.pc = 0x1_2344;
        cpu.step(&mut memory).unwrap();
        assert_eq!(cpu.step(&mut memory), Ok(5), "{name}");
        assert_eq!((cpu.pc, cpu.sp), (0x1_2346, RAM_END), "{name}");
    }
}

/// An interrupt pushes three bytes and takes five cycles.
///
/// DS40002211A section 7.8.1: "The interrupt execution response for all the
/// enabled AVR interrupts is five clock cycles minimum ... During these five
/// clock cycle period, the Program Counter is pushed onto the Stack." Section
/// 7.6: three bytes on the ATmega2560.
#[test]
fn an_interrupt_pushes_three_bytes_and_takes_five_cycles() {
    let (mut cpu, mut memory) = atmega2560(&[]);
    cpu.pc = 0x1_ABCD;
    assert_eq!(cpu.interrupt(&mut memory, 0x02), Ok(5));
    assert_eq!((cpu.pc, cpu.sp), (0x02, RAM_END - 3));
    assert_eq!(stacked(&memory, cpu.sp), [0x01, 0xAB, 0xCD]);
    assert_eq!(cpu.interrupt_cycles(), 5);
}

/// EICALL jumps to EIND:Z, pushes three bytes and takes 4 cycles.
///
/// DS40002211A section 7.6.2: "For EICALL/EIJMP instructions, the
/// Indirect-pointer to the subroutine/routine is a concatenation of EIND,
/// ZH, and ZL." Chapter 34 and DS40002198B table 6-51: EICALL takes 4
/// cycles.
#[test]
fn eicall_calls_eind_and_z_in_four_cycles() {
    let program = [ldi(16, 1), out(EIND_IO, 16), ldi(30, 0x00), ldi(31, 0x80), EICALL];
    let (mut cpu, mut memory) = atmega2560(&[(0, &program)]);
    for _ in 0..4 {
        cpu.step(&mut memory).unwrap();
    }
    assert_eq!(cpu.step(&mut memory), Ok(4));
    assert_eq!((cpu.pc, cpu.sp), (0x1_8000, RAM_END - 3));
    assert_eq!(stacked(&memory, cpu.sp), [0x00, 0x00, 0x05]);
}

/// EIJMP jumps to EIND:Z in 2 cycles.
///
/// DS40002211A section 7.6.2, and chapter 34 and DS40002198B table 6-52:
/// EIJMP takes 2 cycles.
#[test]
fn eijmp_jumps_to_eind_and_z_in_two_cycles() {
    let program = [ldi(16, 1), out(EIND_IO, 16), ldi(30, 0x34), ldi(31, 0x12), EIJMP];
    let (mut cpu, mut memory) = atmega2560(&[(0, &program)]);
    for _ in 0..4 {
        cpu.step(&mut memory).unwrap();
    }
    assert_eq!(cpu.step(&mut memory), Ok(2));
    assert_eq!((cpu.pc, cpu.sp), (0x1_1234, RAM_END));
}

/// ICALL and IJMP jump to Z, whatever EIND holds, also from the upper half
/// of flash.
///
/// DS40002211A section 7.6.2: "Note that ICALL and IJMP are not affected by
/// the EIND setting." Chapter 34 gives both as "PC ← Z", which clears the
/// bits above Z.
#[test]
fn icall_and_ijmp_ignore_eind() {
    for (op, name) in [(ICALL, "ICALL"), (IJMP, "IJMP")] {
        let program = [ldi(16, 1), out(EIND_IO, 16), ldi(30, 0x34), ldi(31, 0x12), op];
        let (mut cpu, mut memory) = atmega2560(&[(0x1_0000, &program)]);
        cpu.pc = 0x1_0000;
        for _ in 0..5 {
            cpu.step(&mut memory).unwrap();
        }
        assert_eq!(cpu.pc, 0x1234, "{name}");
    }
}

/// EIND resets to 0, and its bits that do not exist read as 0.
///
/// DS40002211A section 7.6.2: the initial value is 0, and "Unused bits in an
/// implementation will always read as zero." Chapter 33 has EIND0 only.
#[test]
fn eind_resets_to_zero_and_reads_only_the_bits_that_exist() {
    let program = [input(17, EIND_IO), ldi(16, 0xFF), out(EIND_IO, 16), input(18, EIND_IO)];
    let (mut cpu, mut memory) = atmega2560(&[(0, &program)]);
    for _ in 0..4 {
        cpu.step(&mut memory).unwrap();
    }
    assert_eq!((cpu.r[17], cpu.r[18]), (0, 1));
    assert_eq!(memory.data[usize::from(EIND)], 0, "EIND is the core's, not the bus's");
    cpu.reset();
    assert_eq!(cpu.eind, 0);
}

/// Without EIND, EICALL and EIJMP are not instructions of the chip, and
/// EIND's address is the bus's.
///
/// DS40002198B table 6-51, note 1: EICALL "is only implemented on devices
/// with 22-bit PC". Section 6.51.1: "This instruction is not available on
/// all devices."
#[test]
fn without_eind_eicall_and_eijmp_are_invalid_and_its_address_is_the_buses() {
    for op in [EICALL, EIJMP] {
        let (mut cpu, mut memory) = core(0, 0x03, &[(0, &[op])]);
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: u32::from(op) };
        assert_eq!(cpu.step(&mut memory), Err(fault));
    }
    let (mut cpu, mut memory) = core(0, 0x03, &[(0, &[input(17, EIND_IO)])]);
    memory.data[usize::from(EIND)] = 0xA5;
    cpu.step(&mut memory).unwrap();
    assert_eq!(cpu.r[17], 0xA5);
}

/// RAMPZ's I/O address. DS40002211A section 7.6.1.
const RAMPZ_IO: u16 = 0x3B;
/// ELPM, into r0. DS40002198B section 6.53.
const ELPM: u16 = 0x95D8;

/// ELPM Rd, Z. DS40002198B section 6.53.
fn elpm(d: u16) -> u16 {
    0x9006 | (d << 4)
}

/// ELPM Rd, Z+. DS40002198B section 6.53.
fn elpm_post_inc(d: u16) -> u16 {
    0x9007 | (d << 4)
}

/// LPM Rd, Z. DS40002198B section 6.72.
fn lpm(d: u16) -> u16 {
    0x9004 | (d << 4)
}

/// Words of program memory that load RAMPZ with `rampz` and Z with `z`.
fn rampz_z_set(rampz: u8, z: u16) -> [u16; 4] {
    let [low, high] = z.to_le_bytes();
    [ldi(16, rampz), out(RAMPZ_IO, 16), ldi(30, low), ldi(31, high)]
}

/// Run the words of `program` from address 0, one instruction each, and
/// return the cycles of the last.
fn run(cpu: &mut Cpu, memory: &mut Memory, instructions: usize) -> Cycles {
    let mut cycles = 0;
    for _ in 0..instructions {
        cycles = cpu.step(memory).unwrap();
    }
    cycles
}

/// Where the ELPM tests keep a word of data: byte address 0x3_4000, above
/// what Z reaches on its own.
const TABLE: u32 = 0x1_A000;

/// ELPM, ELPM Rd, Z and ELPM Rd, Z+ read the byte at RAMPZ:Z, low byte of
/// the word at an even address, and take 3 cycles.
///
/// DS40002211A section 7.6.1: "For ELPM/SPM instructions, the Z-pointer is a
/// concatenation of RAMPZ, ZH, and ZL." DS40002198B section 6.53.1: the
/// least significant bit selects the low byte (0) or the high byte (1).
/// Table 6-53 and DS40002211A chapter 34: 3 cycles.
#[test]
fn elpm_reads_the_byte_at_rampz_and_z_in_three_cycles() {
    for (op, d) in [(ELPM, 0_usize), (elpm(17), 17), (elpm_post_inc(17), 17)] {
        let mut program = rampz_z_set(3, 0x4001).to_vec();
        program.push(op);
        let (mut cpu, mut memory) = atmega2560(&[(0, &program), (TABLE, &[0xBEEF])]);
        assert_eq!(run(&mut cpu, &mut memory, 5), 3, "{op:#06x}");
        assert_eq!(cpu.r[d], 0xBE, "{op:#06x}");
    }
    let mut program = rampz_z_set(3, 0x4000).to_vec();
    program.push(elpm(17));
    let (mut cpu, mut memory) = atmega2560(&[(0, &program), (TABLE, &[0xBEEF])]);
    run(&mut cpu, &mut memory, 5);
    assert_eq!(cpu.r[17], 0xEF);
}

/// ELPM and ELPM Rd, Z leave RAMPZ:Z as they were. ELPM Rd, Z+ increments
/// them as one value, carrying out of Z into RAMPZ.
///
/// DS40002198B section 6.53.1: "The incrementation applies to the entire
/// 24-bit concatenation of the RAMPZ and Z-Pointer Registers."
#[test]
fn elpm_post_increment_carries_out_of_z_into_rampz() {
    for op in [ELPM, elpm(17)] {
        let mut program = rampz_z_set(1, 0xFFFF).to_vec();
        program.push(op);
        let (mut cpu, mut memory) = atmega2560(&[(0, &program)]);
        run(&mut cpu, &mut memory, 5);
        assert_eq!((cpu.rampz, cpu.reg16(Z)), (1, 0xFFFF), "{op:#06x}");
    }
    let mut program = rampz_z_set(1, 0xFFFF).to_vec();
    program.push(elpm_post_inc(17));
    let (mut cpu, mut memory) = atmega2560(&[(0, &program), (0xFFFF, &[0xA55A])]);
    run(&mut cpu, &mut memory, 5);
    assert_eq!(cpu.r[17], 0xA5, "the high byte of the word at 0xFFFF");
    assert_eq!((cpu.rampz, cpu.reg16(Z)), (2, 0x0000));
}

/// LPM reads Z alone, whatever RAMPZ holds.
///
/// DS40002211A section 7.6.1: "Note that LPM is not affected by the RAMPZ
/// setting."
#[test]
fn lpm_ignores_rampz() {
    let mut program = rampz_z_set(3, 0x4001).to_vec();
    program.push(lpm(17));
    let (mut cpu, mut memory) = atmega2560(&[(0, &program), (0x2000, &[0x1234])]);
    run(&mut cpu, &mut memory, 5);
    assert_eq!(cpu.r[17], 0x12);
}

/// ELPM r30, Z+ and ELPM r31, Z+ are undefined, and stop the run.
///
/// DS40002198B section 6.53.1: "The result of these combinations is
/// undefined: ELPM r30, Z+ / ELPM r31, Z+".
#[test]
fn elpm_post_increment_into_z_is_unpredictable() {
    for d in [30, 31] {
        let (mut cpu, mut memory) = atmega2560(&[(0, &[elpm_post_inc(d)])]);
        let what = "ELPM r30, Z+ or ELPM r31, Z+";
        assert_eq!(cpu.step(&mut memory), Err(ComponentFault::Unpredictable { pc: 0, what }));
    }
}

/// RAMPZ resets to 0, and its bits that do not exist read as 0.
///
/// DS40002211A section 7.6.1: the initial value is 0, and "Unused bits in an
/// implementation will always read as zero." Chapter 33 has RAMPZ1 and
/// RAMPZ0 only.
#[test]
fn rampz_resets_to_zero_and_reads_only_the_bits_that_exist() {
    let program = [input(17, RAMPZ_IO), ldi(16, 0xFF), out(RAMPZ_IO, 16), input(18, RAMPZ_IO)];
    let (mut cpu, mut memory) = atmega2560(&[(0, &program)]);
    run(&mut cpu, &mut memory, 4);
    assert_eq!((cpu.r[17], cpu.r[18]), (0, 0x03));
    assert_eq!(memory.data[usize::from(RAMPZ)], 0, "RAMPZ is the core's, not the bus's");
    cpu.reset();
    assert_eq!(cpu.rampz, 0);
}

/// Without RAMPZ, the ELPM instructions are not instructions of the chip,
/// and RAMPZ's address is the bus's.
///
/// DS40002198B section 6.53.1: "This instruction is not available on all
/// devices." DS40002211A chapter 34: "ELPM does not exist in ATmega640."
#[test]
fn without_rampz_elpm_is_invalid_and_its_address_is_the_buses() {
    for op in [ELPM, elpm(17), elpm_post_inc(17)] {
        let (mut cpu, mut memory) = core(1, 0, &[(0, &[op])]);
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: u32::from(op) };
        assert_eq!(cpu.step(&mut memory), Err(fault));
    }
    let (mut cpu, mut memory) = core(1, 0, &[(0, &[input(17, RAMPZ_IO)])]);
    memory.data[usize::from(RAMPZ)] = 0xA5;
    cpu.step(&mut memory).unwrap();
    assert_eq!(cpu.r[17], 0xA5);
}

/// LDS Rd, k. DS40002198B section 6.71.
fn lds(d: u16, k: u16) -> [u16; 2] {
    [0x9000 | (d << 4), k]
}

/// STS k, Rr. DS40002198B section 6.124.
fn sts(k: u16, r: u16) -> [u16; 2] {
    [0x9200 | (r << 4), k]
}

/// LDS and STS are accesses through the data space whatever they reach,
/// the registers the core holds included, and IN and OUT are not.
///
/// DS40002211A section 9.1.1 has only that internal accesses show on the
/// pins of the external memory interface. On an Arduino Mega 2560 an LDS
/// of r16, GPIOR0 or SRAM gave an ALE pulse, and an IN or OUT of GPIOR0
/// none: `tests/firmware/xmem-internal.c`.
#[test]
fn lds_and_sts_go_through_the_data_space_and_in_and_out_do_not() {
    let program = [lds(17, 0x0010), sts(0x1000, 17)].concat();
    let program = [&program[..], &[input(18, 0x1E), out(0x1E, 18)]].concat();
    let (mut cpu, mut memory) = atmega2560(&[(0, &program)]);
    memory.data[0x3E] = 0x5A;
    cpu.r[16] = 0xA5;
    for _ in 0..4 {
        cpu.step(&mut memory).unwrap();
    }
    assert_eq!(memory.noted, [(0x0010, None, 1), (0x1000, Some(0xA5), 1)]);
    assert_eq!(cpu.r[18], 0x5A, "IN still reads");
}

/// RCALL pushes its three bytes through the data space, all in its access
/// cycle, low byte first.
#[test]
fn rcall_pushes_through_the_data_space() {
    let (mut cpu, mut memory) = atmega2560(&[(0, &[RCALL_PLUS_ONE])]);
    cpu.step(&mut memory).unwrap();
    let sp = RAM_END;
    let pushed = [(sp, Some(0x01), 1), (sp - 1, Some(0x00), 1), (sp - 2, Some(0x00), 1)];
    assert_eq!(memory.noted, pushed);
}

/// LPM r30, Z+ and LPM r31, Z+ are undefined, and stop the run.
///
/// DS40002198B section 6.72.1: "The result of these combinations is
/// undefined: LPM r30, Z+ / LPM r31, Z+".
#[test]
fn lpm_post_increment_into_z_is_unpredictable() {
    for d in [30, 31] {
        let (mut cpu, mut memory) = atmega2560(&[(0, &[0x9005 | (d << 4)])]);
        let what = "LPM r30, Z+ or LPM r31, Z+";
        assert_eq!(cpu.step(&mut memory), Err(ComponentFault::Unpredictable { pc: 0, what }));
    }
}

/// A load or store through X, Y or Z with post-increment or
/// pre-decrement is undefined for the two registers of that pointer, and
/// stops the run. Through another register it runs.
///
/// DS40002198B sections 6.66 to 6.68 and 6.114 to 6.116, for example
/// "The result of these combinations is undefined: LD r26, X+ / LD r27, X+
/// / LD r26, -X / LD r27, -X".
#[test]
fn a_load_or_store_that_moves_its_own_pointer_is_unpredictable() {
    let pointers = [
        (26, [0xD, 0xE], "X+ or -X", "r26 or r27"),
        (28, [0x9, 0xA], "Y+ or -Y", "r28 or r29"),
        (30, [0x1, 0x2], "Z+ or -Z", "r30 or r31"),
    ];
    for (pointer, kinds, how, registers) in pointers {
        for kind in kinds {
            for (base, verb) in [(0x9000, "LD"), (0x9200, "ST")] {
                for d in [pointer, pointer + 1] {
                    let (mut cpu, mut memory) = atmega2560(&[(0, &[base | (d << 4) | kind])]);
                    let what = format!("{verb} {registers} through {how}");
                    match cpu.step(&mut memory) {
                        Err(ComponentFault::Unpredictable { pc: 0, what: got }) => {
                            assert_eq!(got, what);
                        }
                        other => panic!("{verb} r{d}, kind {kind:#x}: {other:?}"),
                    }
                }
                // The pointer at 0x1000, inside SRAM, and r16 not a byte of it.
                let (mut cpu, mut memory) = atmega2560(&[(0, &[base | (16 << 4) | kind])]);
                cpu.reg16_set(pointer as usize, 0x1000);
                assert_eq!(cpu.step(&mut memory), Ok(2), "{verb} r16, kind {kind:#x}");
            }
        }
    }
}
