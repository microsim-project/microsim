//! Tests of the reduced core on its own, on a bus of plain memory.

use microsim_core::FindingKind;

use super::*;
use crate::cpu::Config;

/// The last address of SRAM. DS40002060A figure 6-1.
const RAM_END: u16 = 0x5F;

/// Memory the core reaches and nothing else, with the I/O registers as plain
/// memory.
struct Memory {
    flash: Vec<u16>,
    data: Vec<u8>,
    /// Each access of the data memory, but those of the registers in the core:
    /// the address and the cycle.
    accesses: Vec<(u16, Cycles)>,
}

impl Bus for Memory {
    type Error = ComponentFault;

    fn fetch(&mut self, word_addr: u32) -> Result<u16, ComponentFault> {
        Ok(self.flash[word_addr as usize])
    }

    fn read(&mut self, addr: u16, cycle: Cycles) -> Result<u8, ComponentFault> {
        self.accesses.push((addr, cycle));
        let byte = self.data.get(usize::from(addr)).copied();
        byte.ok_or(ComponentFault::BadDataAddress { addr: addr.into() })
    }

    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), ComponentFault> {
        self.accesses.push((addr, cycle));
        let byte = self.data.get_mut(usize::from(addr));
        *byte.ok_or(ComponentFault::BadDataAddress { addr: addr.into() })? = value;
        Ok(())
    }

    fn bit_write(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cycle: Cycles,
    ) -> Result<(), ComponentFault> {
        self.accesses.push((addr, cycle));
        let byte = &mut self.data[usize::from(addr)];
        *byte = *byte & !(1 << bit) | u8::from(value) << bit;
        Ok(())
    }

    fn report(&mut self, kind: FindingKind, _: Cycles) -> Result<(), ComponentFault> {
        panic!("{kind:?}")
    }

    fn sleep(&mut self) -> Result<bool, ComponentFault> {
        Ok(true)
    }

    fn watchdog_restart(&mut self) -> Result<(), ComponentFault> {
        Ok(())
    }
}

/// An ATtiny10's core, and memory with `program` in flash from 0. X, Y and Z
/// point at 0x48, 0x50 and 0x58, and SREG and the other registers are 0.
fn attiny10(program: &[u16]) -> (ReducedCpu, Memory) {
    let config = Config {
        pc_mask: 0x1FF,
        sp_reset: RAM_END,
        ram_start: 0x40,
        reset_vector: 0,
        three_byte_pc: false,
        eind_mask: 0,
        rampz_mask: 0,
        multiply: false,
        long_jumps: false,
        sph: true,
    };
    let mut flash = vec![0; 0x200];
    flash[..program.len()].copy_from_slice(program);
    let mut cpu = ReducedCpu::new(config);
    for (pointer, address) in [(X, 0x48), (Y, 0x50), (Z, 0x58)] {
        cpu.reg16_set(pointer, address);
    }
    (cpu, Memory { flash, data: vec![0; usize::from(RAM_END) + 1], accesses: Vec::new() })
}

/// What the first instruction of `program` does from [`attiny10`]'s state.
fn after(program: &[u16]) -> (Result<Cycles, ComponentFault>, ReducedCpu, Memory) {
    let (mut cpu, mut memory) = attiny10(program);
    let result = cpu.step(&mut memory);
    (result, cpu, memory)
}

fn cycles(program: &[u16]) -> Cycles {
    after(program).0.unwrap()
}

// DS40002060A chapter 20.
#[test]
fn instructions_on_registers_take_a_cycle() {
    let instructions = [
        0x0F01, // add r16, r17
        0x1F01, // adc r16, r17
        0x1B01, // sub r16, r17
        0x5011, // subi r17, 1
        0x0B01, // sbc r16, r17
        0x4011, // sbci r17, 1
        0x2301, // and r16, r17
        0x7011, // andi r17, 1
        0x2B01, // or r16, r17
        0x6011, // ori r17, 1
        0x2701, // eor r16, r17
        0x9500, // com r16
        0x9501, // neg r16
        0x9503, // inc r16
        0x950A, // dec r16
        0x1701, // cp r16, r17
        0x0701, // cpc r16, r17
        0x3011, // cpi r17, 1
        0x9506, // lsr r16
        0x9507, // ror r16
        0x9505, // asr r16
        0x9502, // swap r16
        0x9408, // sec
        0x94F8, // cli
        0xFB01, // bst r16, 1
        0xF901, // bld r16, 1
        0x2F01, // mov r16, r17
        0xE011, // ldi r17, 1
        0x0000, // nop
        0x95A8, // wdr
        0x9588, // sleep
    ];
    for op in instructions {
        assert_eq!(cycles(&[op]), 1, "{op:#06x}");
    }
}

// DS40002060A chapter 20: LD "1/2", "2" and "2/3", ST 1, 1 and 2.
#[test]
fn loads_and_stores_through_pointers_take_a_cycle_or_two() {
    // Through a pointer, one that is incremented after and one that is
    // decremented before, for X, Y and Z.
    let loads = [[0x910C, 0x910D, 0x910E], [0x8108, 0x9109, 0x910A], [0x8100, 0x9101, 0x9102]];
    for (ops, (pointer, address)) in loads.into_iter().zip([(X, 0x48), (Y, 0x50), (Z, 0x58)]) {
        let effects = [(address, address, 0, 1), (address, address + 1, 0, 2)];
        let effects = effects.into_iter().chain([(address - 1, address - 1, 1, 2)]);
        for (op, (reached, left, cycle, taken)) in ops.into_iter().zip(effects) {
            let (mut cpu, mut memory) = attiny10(&[op, op | 0x0200]);
            memory.data[usize::from(reached)] = 0xA5;
            assert_eq!(cpu.step(&mut memory).unwrap(), taken, "{op:#06x}");
            assert_eq!((cpu.r[16], cpu.reg16(pointer)), (0xA5, left), "{op:#06x}");
            assert_eq!(memory.accesses, [(reached, cycle)], "{op:#06x}");

            // The same as a store.
            cpu.reg16_set(pointer, address);
            memory.data[usize::from(reached)] = 0;
            memory.accesses.clear();
            let store = if cycle == 1 { 2 } else { 1 };
            assert_eq!(cpu.step(&mut memory).unwrap(), store, "{:#06x}", op | 0x0200);
            assert_eq!((memory.data[usize::from(reached)], cpu.reg16(pointer)), (0xA5, left));
            assert_eq!(memory.accesses, [(reached, cycle)]);
        }
    }
}

// DS40002198B sections 6.71 and 6.118. DS40002060A chapter 20: a cycle each,
// where the manual gives LDS two. Microchip's simulator takes one.
#[test]
fn lds_and_sts_of_one_word_reach_the_addresses_from_0x40() {
    for (op, address) in [(0xA900, 0x40), (0xA90F, 0x4F), (0xAB00, 0x50), (0xAB0F, 0x5F)] {
        let (mut cpu, mut memory) = attiny10(&[op, op & !0x0800 | 0x00F0]);
        cpu.r[16] = 0x5A;
        assert_eq!(cpu.step(&mut memory).unwrap(), 1);
        assert_eq!(memory.data[address], 0x5A, "{op:#06x}");
        assert_eq!(cpu.step(&mut memory).unwrap(), 1);
        assert_eq!(cpu.r[31], 0x5A, "{op:#06x}");
        assert_eq!(memory.accesses, [(address as u16, 0); 2]);
    }
    // The rest of what they reach: "limited to the address range 0x40...0xbf".
    assert_eq!([0xA500, 0xA70F].map(direct_address), [0x60, 0x7F]);
    assert_eq!([0xA000, 0xA20F, 0xA400, 0xA60F].map(direct_address), [0x80, 0x9F, 0xA0, 0xBF]);
    let (result, ..) = after(&[0xA000]);
    assert_eq!(result, Err(ComponentFault::BadDataAddress { addr: 0x80 }));
}

// DS40002060A chapter 20 has PUSH take two cycles and POP two, DS40002198B
// tables 6-86 and 6-85 one and three. Microchip's simulator takes one and two.
#[test]
fn push_takes_a_cycle_and_pop_two() {
    let (mut cpu, mut memory) = attiny10(&[0x930F, 0x911F]);
    cpu.r[16] = 0x5A;
    assert_eq!((cpu.step(&mut memory).unwrap(), cpu.sp), (1, 0x5E));
    assert_eq!(memory.data[0x5F], 0x5A);
    assert_eq!((cpu.step(&mut memory).unwrap(), cpu.sp, cpu.r[17]), (2, 0x5F, 0x5A));
    assert_eq!(memory.accesses, [(0x5F, 0), (0x5F, 1)]);
}

// DS40002060A chapter 20: RJMP and IJMP 2, RCALL and ICALL "3/4", RET and RETI
// "4/5". DS40002198B has RCALL and ICALL take 3, and RET and RETI 6.
// Microchip's simulator takes 4 and 3, and 4.
#[test]
fn jumps_calls_and_returns_take_their_cycles() {
    // rjmp .+4
    let (result, cpu, _) = after(&[0xC002]);
    assert_eq!((result, cpu.pc), (Ok(2), 3));
    // ijmp, with Z = 0x58
    let (result, cpu, _) = after(&[0x9409]);
    assert_eq!((result, cpu.pc), (Ok(2), 0x58));

    // rcall .+2, to ret
    let (mut cpu, mut memory) = attiny10(&[0xD001, 0, 0x9508]);
    assert_eq!((cpu.step(&mut memory).unwrap(), cpu.pc, cpu.sp), (4, 2, 0x5D));
    assert_eq!(memory.data[0x5E..=0x5F], [0, 1]);
    assert_eq!((cpu.step(&mut memory).unwrap(), cpu.pc, cpu.sp), (4, 1, 0x5F));

    // icall, to reti at 0x58
    let (mut cpu, mut memory) = attiny10(&[0x9509]);
    memory.flash[0x58] = 0x9518;
    assert_eq!((cpu.step(&mut memory).unwrap(), cpu.pc, cpu.sp), (3, 0x58, 0x5D));
    assert_eq!((cpu.step(&mut memory).unwrap(), cpu.pc, cpu.sreg), (4, 1, flag::I));
}

// DS40002060A chapter 20: "1/2".
#[test]
fn a_branch_takes_a_cycle_more_when_it_is_taken() {
    // breq .+2 and brne .+2, with Z clear, then set.
    for (op, sreg, taken) in
        [(0xF009, 0, false), (0xF009, flag::Z, true), (0xF409, 0, true), (0xF409, flag::Z, false)]
    {
        let (mut cpu, mut memory) = attiny10(&[op]);
        cpu.sreg = sreg;
        let expected = if taken { (2, 2) } else { (1, 1) };
        assert_eq!((cpu.step(&mut memory).unwrap(), cpu.pc), expected, "{op:#06x} {sreg:#04x}");
    }
}

// DS40002060A chapter 20: "1/2/3". No instruction has two words here, not even
// what LDS is on other cores.
#[test]
fn a_skip_takes_two_cycles_whatever_it_skips() {
    let skips = [
        (0x1301, 0x1303), // cpse r16, r17, and r16, r19
        (0xFD20, 0xFF20), // sbrc r18, 0, and sbrs
        (0x9B00, 0x9900), // sbis 0, 0, and sbic
    ];
    for (goes_on, other) in skips {
        for (op, skipped) in [(goes_on, false), (other, true)] {
            let (mut cpu, mut memory) = attiny10(&[op, 0x9100]);
            (cpu.r[17], cpu.r[18]) = (1, 0);
            // The instructions that go on do so with these.
            if op & 0xF000 != 0x1000 {
                (cpu.r[18], memory.data[0]) = (1, 0);
            }
            let expected = if skipped { (2, 2) } else { (1, 1) };
            assert_eq!((cpu.step(&mut memory).unwrap(), cpu.pc), expected, "{op:#06x}");
        }
    }
}

// DS40002060A chapter 20: IN, OUT, SBI and CBI take a cycle. Section 5.1: "The
// I/O memory can be accessed as the data space locations, 0x0000 - 0x003F."
#[test]
fn io_registers_are_at_their_own_addresses_in_the_data_space() {
    // out 0x2F, r16; in r17, 0x2F; sbi 0x1F, 7; cbi 0x1F, 7
    let (mut cpu, mut memory) = attiny10(&[0xBD0F, 0xB51F, 0x9AFF, 0x98FF]);
    cpu.r[16] = 0x5A;
    let mut run = || (cpu.step(&mut memory).unwrap(), memory.data[0x2F], memory.data[0x1F]);
    assert_eq!(
        [run(), run(), run(), run()],
        [(1, 0x5A, 0), (1, 0x5A, 0), (1, 0x5A, 0x80), (1, 0x5A, 0)]
    );
    assert_eq!(cpu.r[17], 0x5A);
    assert_eq!(memory.accesses, [(0x2F, 0), (0x2F, 0), (0x1F, 0), (0x1F, 0)]);
}

// DS40002060A section 5.8.2 and 5.8.3 and chapter 19. Microchip's simulator
// keeps seven bits of SP, where section 5.8.2 has sixteen that can be written.
#[test]
fn sp_and_sreg_are_at_0x3d_to_0x3f() {
    // out SPL, r16; out SPH, r17; out SREG, r18; then in to r19 to r21
    let (mut cpu, mut memory) = attiny10(&[0xBF0D, 0xBF1E, 0xBF2F, 0xB73D, 0xB74E, 0xB75F]);
    cpu.r[16..19].copy_from_slice(&[0x12, 0x34, 0x56]);
    for _ in 0..6 {
        cpu.step(&mut memory).unwrap();
    }
    assert_eq!((cpu.sp, cpu.sreg), (0x3412, 0x56));
    assert_eq!(cpu.r[19..22], [0x12, 0x34, 0x56]);
    assert!(memory.accesses.is_empty());
}

// DS40002060A section 5.8.2: SP starts at RAMEND.
#[test]
fn registers_are_not_in_the_data_space() {
    // ld r16, Z, with Z = 0x0010, where r16 is on other cores.
    let (mut cpu, mut memory) = attiny10(&[0x8100]);
    assert_eq!(cpu.sp, RAM_END);
    cpu.r[16] = 0xFF;
    cpu.reg16_set(Z, 0x10);
    memory.data[0x10] = 0x77;
    cpu.step(&mut memory).unwrap();
    assert_eq!((cpu.r[16], &memory.accesses[..]), (0x77, &[(0x10, 0)][..]));
}

// DS40002060A chapter 20 lists none of these. The manual's tables 5-2 to 5-6
// have "N/A" for AVRrc.
#[test]
fn instructions_that_the_reduced_core_lacks_are_invalid() {
    let missing = [
        0x0189, // movw r16, r18
        0x0201, // muls r16, r17
        0x0301, // mulsu r16, r17
        0x9F01, // mul r16, r17
        0x9601, // adiw r24, 1
        0x9701, // sbiw r24, 1
        0x8101, // ldd r16, Z+1
        0x8309, // std Y+1, r16
        0x8D08, // ldd r16, Y+24
        0x9100, // lds r16, k
        0x9300, // sts k, r16
        0x9104, // lpm r16, Z
        0x9105, // lpm r16, Z+
        0x95C8, // lpm
        0x95E8, // spm
        0x9106, // elpm r16, Z
        0x940C, // jmp
        0x940E, // call
        0x950C, // jmp, with bits of the address where Rd is
        0x9419, // eijmp
        0x9519, // eicall
        0x9304, // xch Z, r16
        0x940B, // des 0
        0x0001, // not an instruction
        0xFF08, // not an instruction
    ];
    for op in missing {
        let (result, cpu, _) = after(&[op]);
        let opcode = u32::from(op);
        assert_eq!(result, Err(ComponentFault::InvalidOpcode { pc: 0, opcode }), "{op:#06x}");
        assert_eq!(cpu.pc, 0);
    }
}

// DS40002060A figure 5-2: "ATtiny4/5/9/10 implement only 16 registers".
#[test]
fn operands_r0_to_r15_are_invalid() {
    let instructions = [
        0x0C10, // add r1, r0
        0x0D00, // add r16, r0
        0x0E00, // add r0, r16
        0x1000, // cpse r0, r0
        0x1410, // cp r1, r0
        0x2C10, // mov r1, r0
        0x2411, // eor r1, r1
        0x9400, // com r0
        0x9403, // inc r0
        0x8000, // ld r0, Z
        0x900C, // ld r0, X
        0x920D, // st X+, r0
        0x900F, // pop r0
        0x920F, // push r0
        0xB000, // in r0, 0
        0xB800, // out 0, r0
        0xF800, // bld r0, 0
        0xFC00, // sbrc r0, 0
    ];
    for op in instructions {
        let opcode = u32::from(op);
        let invalid = ComponentFault::InvalidOpcode { pc: 0, opcode };
        assert_eq!(after(&[op]).0, Err(invalid), "{op:#06x}");
    }
}

// DS40002198B sections 6.66 to 6.68 and 6.114 to 6.116: "The result of these
// combinations is undefined".
#[test]
fn a_load_into_the_pointer_that_it_changes_is_undefined() {
    // ld r26, X+; ld r29, -Y; st Z+, r30
    for op in [0x91AD, 0x91DA, 0x93E1] {
        let (result, ..) = after(&[op]);
        assert!(matches!(result, Err(ComponentFault::Unpredictable { pc: 0, .. })), "{op:#06x}");
    }
}

// DS40002060A section 5.7.1: four cycles.
#[test]
fn an_interrupt_takes_four_cycles_and_clears_i() {
    let (mut cpu, mut memory) = attiny10(&[]);
    (cpu.pc, cpu.sreg) = (0x123, flag::I | flag::C);
    assert!(cpu.can_interrupt());
    assert_eq!(cpu.interrupt(&mut memory, 5).unwrap(), 4);
    assert_eq!((cpu.pc, cpu.sreg, cpu.sp), (5, flag::C, 0x5D));
    assert_eq!(memory.data[0x5E..=0x5F], [0x01, 0x23]);
}

// DS40002060A section 5.7: "the instruction following SEI will be executed
// before any pending interrupts".
#[test]
fn an_instruction_runs_after_sei_before_an_interrupt() {
    let (mut cpu, mut memory) = attiny10(&[0x9478, 0]);
    cpu.step(&mut memory).unwrap();
    assert!(!cpu.can_interrupt());
    cpu.step(&mut memory).unwrap();
    assert!(cpu.can_interrupt());
}
