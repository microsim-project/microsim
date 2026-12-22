//! Tests of the AVR core on the ATmega328P memory map.
//!
//! Flag tests compare the core, which uses the bitwise formulas from the
//! datasheet, against a reference written with plain wide arithmetic.

use super::ComponentFault;
use super::asm::Asm;
use super::atmega16u2;
use super::atmega48::{self, ATMEGA328P};
use super::atmega328p::{self, Mcu, PART, RAM_END, Standalone, Stop};
use super::cpu::flag::{C, H, I, N, S, T, V, Z};
use super::device::Device;
use super::exint;
use super::testing::{
    Board, build, build_for, crystal, crystal_for, elf_flash, in_atmega328p, in_peripheral, label,
    load_elf, load_elf_for, mcu_with, place_crystal, read_pd2, run_to_halt, step_to,
};
use super::timer8::Timer8;
use microsim_asm::avr_asm;
use microsim_core::PeripheralFault;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::task::Async;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::{Clock, Sim};
use microsim_core::units::Frequency;
use microsim_core::{Component, Fault, FindingKind};
use microsim_loader::{EM_AVR, Segment, parse_elf};

// ---- the assembler itself ----

/// The assembler gives the encodings avr-gcc gives, so that it and the
/// decoder are not only checked against each other.
#[test]
fn assembler_matches_toolchain_encodings() {
    let mut a = Asm::new();
    a.eor(1, 1)
        .out(0x3F, 1)
        .ldi(28, 0xFF)
        .ldi(29, 0x08)
        .out(0x3E, 29)
        .out(0x3D, 28)
        .call(0x0040)
        .jmp(0x0044)
        .sbi(0x04, 5)
        .sbi(0x05, 5)
        .cbi(0x05, 5)
        .ldi(18, 0xFF)
        .subi(18, 1)
        .sbci(24, 0)
        .sbci(25, 0)
        .push(28)
        .pop(28)
        .input(28, 0x3D)
        .input(29, 0x3E)
        .sbiw(24, 1)
        .adiw(24, 1)
        .movw(24, 28)
        .lds(24, 0x0100)
        .sts(0x0100, 24)
        .ret()
        .reti()
        .sei()
        .cli();
    let here = a.here();
    a.brne(here - 3);
    a.halt();

    let elf = avr_asm!(
        "
            eor r1, r1
            out SREG, r1
            ldi r28, 0xFF
            ldi r29, 0x08
            out SPH, r29
            out SPL, r28
            call 0x80
            jmp 0x88
            sbi DDRB, 5
            sbi PORTB, 5
            cbi PORTB, 5
            ldi r18, 0xFF
            subi r18, 1
            sbci r24, 0
            sbci r25, 0
            push r28
            pop r28
            in r28, SPL
            in r29, SPH
            sbiw r24, 1
            adiw r24, 1
            movw r24, r28
            lds r24, 0x0100
            sts 0x0100, r24
            ret
        back:
            reti
            sei
            cli
            brne back
        done:
            rjmp done
        "
    );
    let flash = &parse_elf(elf, EM_AVR).unwrap()[0];
    let words: Vec<u16> = flash.data.chunks(2).map(|w| u16::from_le_bytes([w[0], w[1]])).collect();
    assert_eq!(a.words, words);
}

// ---- flags, exhaustively ----

fn reference_flags(result: u8, carry: bool, signed: i32, half: bool, zero: bool) -> u8 {
    let n = result & 0x80 != 0;
    let v = !(-128..=127).contains(&signed);
    let mut flags = 0;
    for (set, mask) in [(carry, C), (zero, Z), (n, N), (v, V), (n ^ v, S), (half, H)] {
        if set {
            flags |= mask;
        }
    }
    flags
}

/// Execute a single two-register instruction on r16 and r17.
fn exec_two_reg(mcu: &mut Standalone, a: u8, b: u8, sreg: u8) -> (u8, u8) {
    mcu.cpu.pc = 0;
    mcu.cpu.r[16] = a;
    mcu.cpu.r[17] = b;
    mcu.cpu.sreg = sreg;
    mcu.step().unwrap();
    (mcu.cpu.r[16], mcu.cpu.sreg)
}

/// ADD and ADC set H, S, V, N, Z and C as wide arithmetic says, for every
/// input, and leave T and I alone.
///
/// DS40002198B sections 6.1 and 6.2: H is "a carry from bit 3", V "two's
/// complement overflow", C "a carry from the MSB of the result".
#[test]
fn add_and_adc_flags_match_arithmetic_for_all_inputs() {
    for (with_carry, program) in
        [(false, avr_asm!("add r16, r17")), (true, avr_asm!("adc r16, r17"))]
    {
        let mut mcu = load_elf(program);
        for a in 0..=255u8 {
            for b in 0..=255u8 {
                for carry_set in [false, true] {
                    // T and I are set to check that they are left alone.
                    let sreg = T | I | if carry_set { C } else { 0 };
                    let c = u32::from(with_carry && carry_set);
                    let sum = u32::from(a) + u32::from(b) + c;
                    let signed = i32::from(a as i8) + i32::from(b as i8) + c as i32;
                    let half = u32::from(a & 15) + u32::from(b & 15) + c > 15;
                    let result = sum as u8;
                    let want =
                        T | I | reference_flags(result, sum > 255, signed, half, result == 0);
                    assert_eq!(
                        exec_two_reg(&mut mcu, a, b, sreg),
                        (result, want),
                        "a={a:#x} b={b:#x} carry={carry_set} adc={with_carry}"
                    );
                }
            }
        }
    }
}

/// SUB, SBC, CP and CPC set their flags as wide arithmetic says, for every
/// input, and SBC and CPC keep Z only if it was set.
///
/// DS40002198B sections 6.45, 6.46, 6.93 and 6.119. For SBC and CPC, Z is
/// "The previous value remains unchanged when the result is zero; cleared
/// otherwise."
#[test]
fn subtract_and_compare_flags_match_arithmetic_for_all_inputs() {
    // (instruction, uses carry and chains Z, stores the result)
    let cases = [
        (avr_asm!("sub r16, r17"), false, true),
        (avr_asm!("sbc r16, r17"), true, true),
        (avr_asm!("cp r16, r17"), false, false),
        (avr_asm!("cpc r16, r17"), true, false),
    ];

    for (program, with_carry, stores) in cases {
        let mut mcu = load_elf(program);
        for a in 0..=255u8 {
            for b in 0..=255u8 {
                for old in [0, C, Z, C | Z] {
                    let c = i32::from(with_carry && old & C != 0);
                    let diff = i32::from(a) - i32::from(b) - c;
                    let signed = i32::from(a as i8) - i32::from(b as i8) - c;
                    let half = i32::from(a & 15) - i32::from(b & 15) - c < 0;
                    let result = diff as u8;
                    let zero = result == 0 && (!with_carry || old & Z != 0);
                    let want = reference_flags(result, diff < 0, signed, half, zero);
                    let want_reg = if stores { result } else { a };
                    assert_eq!(
                        exec_two_reg(&mut mcu, a, b, old),
                        (want_reg, want),
                        "a={a:#x} b={b:#x} old={old:#x} carry={with_carry}"
                    );
                }
            }
        }
    }
}

/// SUBI, SBCI and CPI give what SUB, SBC and CP give with the constant in a
/// register.
///
/// DS40002198B sections 6.47, 6.94 and 6.120 give the same flags as
/// sections 6.45, 6.93 and 6.119.
#[test]
fn immediate_subtracts_agree_with_register_forms() {
    for k in [0x00u8, 0x01, 0x0F, 0x10, 0x7F, 0x80, 0xFF] {
        let mut imm = build(|p| {
            p.subi(16, k).halt();
        });
        let mut imm_carry = build(|p| {
            p.sbci(16, k).halt();
        });
        let mut cmp = build(|p| {
            p.cpi(16, k).halt();
        });
        let mut reg = load_elf(avr_asm!("sub r16, r17"));
        let mut reg_carry = load_elf(avr_asm!("sbc r16, r17"));
        for a in 0..=255u8 {
            for old in [0, C, Z, C | Z] {
                let want = exec_two_reg(&mut reg, a, k, old);
                assert_eq!(exec_two_reg(&mut imm, a, 0, old), want);
                assert_eq!(exec_two_reg(&mut cmp, a, 0, old), (a, want.1));
                let want = exec_two_reg(&mut reg_carry, a, k, old);
                assert_eq!(exec_two_reg(&mut imm_carry, a, 0, old), want);
            }
        }
    }
}

/// NEG gives what subtracting from zero gives, flags included.
///
/// DS40002198B section 6.80: NEG "Replaces the contents of register Rd with
/// its two's complement".
#[test]
fn neg_is_subtraction_from_zero() {
    let mut neg = load_elf(avr_asm!("neg r17"));
    let mut sub = load_elf(avr_asm!("sub r16, r17"));
    for a in 0..=255u8 {
        neg.cpu.pc = 0;
        neg.cpu.r[17] = a;
        neg.cpu.sreg = 0;
        neg.step().unwrap();
        let (result, flags) = exec_two_reg(&mut sub, 0, a, 0);
        assert_eq!((neg.cpu.r[17], neg.cpu.sreg), (result, flags), "a={a:#x}");
    }
}

/// INC and DEC leave C and H alone, and set V on signed overflow.
///
/// DS40002198B sections 6.49 and 6.61: neither changes C or H, and V is set
/// only for 0x7F to 0x80 and 0x80 to 0x7F.
#[test]
fn inc_and_dec_leave_carry_and_flag_signed_overflow() {
    for (is_inc, carry) in [(true, 0), (true, C), (false, 0), (false, C)] {
        let mut mcu = load_elf(if is_inc { avr_asm!("inc r16") } else { avr_asm!("dec r16") });
        for a in 0..=255u8 {
            let result = if is_inc { a.wrapping_add(1) } else { a.wrapping_sub(1) };
            let signed = i32::from(a as i8) + if is_inc { 1 } else { -1 };
            // Carry and half-carry must pass through unchanged.
            let want =
                carry | H | (reference_flags(result, false, signed, false, result == 0) & !(C | H));
            assert_eq!(exec_two_reg(&mut mcu, a, 0, carry | H), (result, want), "a={a:#x}");
        }
    }
}

/// The logic, shift and bit instructions set their flags as the manual
/// gives them.
///
/// DS40002198B sections 6.4, 6.5, 6.54, 6.82 and 6.83: the logic
/// instructions clear V. Section 6.44: COM sets C. Sections 6.6, 6.74 and
/// 6.92: a shift puts the bit shifted out in C, and V is N ⊕ C. Sections
/// 6.121, 6.31 and 6.8 cover SWAP, BST and BLD.
#[test]
fn logic_and_shift_instructions_set_their_flags() {
    // (program, r16, r17, sreg before) -> (r16, sreg after)
    let run = |program: &[u8], a: u8, b: u8, sreg: u8| {
        let mut mcu = load_elf(program);
        exec_two_reg(&mut mcu, a, b, sreg)
    };
    // Logic clears V and leaves C and H alone.
    assert_eq!(run(avr_asm!("and r16, r17"), 0xF0, 0x0F, C | V | H), (0x00, C | H | Z));
    assert_eq!(run(avr_asm!("or r16, r17"), 0x80, 0x01, V), (0x81, N | S));
    assert_eq!(run(avr_asm!("eor r16, r17"), 0xFF, 0xFF, 0), (0x00, Z));
    assert_eq!(run(avr_asm!("andi r16, 0x0F"), 0x3C, 0, 0), (0x0C, 0));
    assert_eq!(run(avr_asm!("ori r16, 0x80"), 0x01, 0, 0), (0x81, N | S));
    // COM always sets carry.
    assert_eq!(run(avr_asm!("com r16"), 0xFF, 0, 0), (0x00, C | Z));
    assert_eq!(run(avr_asm!("com r16"), 0x0F, 0, 0), (0xF0, C | N | S));
    // Shifts: C is the bit shifted out, V = N xor C, S = N xor V.
    assert_eq!(run(avr_asm!("lsr r16"), 0x01, 0, 0), (0x00, C | Z | V | S));
    assert_eq!(run(avr_asm!("lsr r16"), 0x80, 0, C), (0x40, 0));
    assert_eq!(run(avr_asm!("asr r16"), 0x81, 0, 0), (0xC0, C | N | S));
    assert_eq!(run(avr_asm!("asr r16"), 0x80, 0, 0), (0xC0, N | V));
    assert_eq!(run(avr_asm!("ror r16"), 0x01, 0, C), (0x80, C | N | S));
    assert_eq!(run(avr_asm!("ror r16"), 0x02, 0, 0), (0x01, 0));
    // SWAP, BST and BLD.
    assert_eq!(run(avr_asm!("swap r16"), 0xA5, 0, 0), (0x5A, 0));
    assert_eq!(run(avr_asm!("bst r17, 3"), 0, 0x08, 0), (0, T));
    assert_eq!(run(avr_asm!("bst r17, 3"), 0, 0xF7, T), (0, 0));
    assert_eq!(run(avr_asm!("bld r16, 6"), 0x00, 0, T), (0x40, T));
    assert_eq!(run(avr_asm!("bld r16, 6"), 0xFF, 0, 0), (0xBF, 0));
}

/// ADIW and SBIW set their flags as 16-bit arithmetic says, in two cycles.
///
/// DS40002198B sections 6.3 and 6.98, tables 6-3 and 6-98.
#[test]
fn adiw_and_sbiw_flags_match_arithmetic() {
    for k in [0u16, 1, 31, 63] {
        let mut add = build(|p| {
            p.adiw(24, k);
        });
        let mut sub = build(|p| {
            p.sbiw(24, k);
        });
        for a in (0..=0xFFFFu16).step_by(7).chain([0x7FFF, 0x8000, 0xFFFF, 0xFFC1]) {
            for (mcu, sign) in [(&mut add, 1i32), (&mut sub, -1)] {
                mcu.cpu.pc = 0;
                mcu.cpu.set_reg16(24, a);
                mcu.cpu.sreg = H | T;
                mcu.step().unwrap();

                let wide = i32::from(a) + sign * i32::from(k);
                let signed = i32::from(a as i16) + sign * i32::from(k);
                let result = wide as u16;
                let n = result & 0x8000 != 0;
                let v = !(-32768..=32767).contains(&signed);
                let mut want = H | T;
                for (set, mask) in [
                    (!(0..=0xFFFF).contains(&wide), C),
                    (result == 0, Z),
                    (n, N),
                    (v, V),
                    (n ^ v, S),
                ] {
                    if set {
                        want |= mask;
                    }
                }
                assert_eq!(
                    (mcu.cpu.reg16(24), mcu.cpu.sreg),
                    (result, want),
                    "a={a:#x} k={k} sign={sign}"
                );
                assert_eq!(mcu.cycles() % 2, 0);
            }
        }
    }
}

/// The multiplies put their product in r1:r0 in two cycles, with C the
/// product's top bit and Z set for zero.
///
/// DS40002198B sections 6.77 to 6.79 and 6.55 to 6.57. The fractional
/// multiplies shift the product left by one, and C is the bit shifted out.
#[test]
fn the_multiplies_put_their_product_in_r1_and_r0() {
    // (emit, r16, r17) -> (r1:r0, sreg)
    let run = |program: &[u8], a: u8, b: u8| {
        let mut mcu = load_elf(program);
        exec_two_reg(&mut mcu, a, b, H | N);
        assert_eq!(mcu.cycles(), 2);
        (mcu.cpu.reg16(0), mcu.cpu.sreg & !(H | N))
    };
    assert_eq!(run(avr_asm!("mul r16, r17"), 0xFF, 0xFF), (0xFE01, C));
    assert_eq!(run(avr_asm!("mul r16, r17"), 0x00, 0xFF), (0x0000, Z));
    assert_eq!(run(avr_asm!("mul r16, r17"), 12, 12), (144, 0));
    assert_eq!(run(avr_asm!("muls r16, r17"), 0xFF, 0xFF), (0x0001, 0)); // -1 * -1
    assert_eq!(run(avr_asm!("muls r16, r17"), 0x80, 0x7F), (0xC080, C)); // -128 * 127
    assert_eq!(run(avr_asm!("mulsu r16, r17"), 0xFF, 0xFF), (0xFF01, C)); // -1 * 255
    assert_eq!(run(avr_asm!("mulsu r16, r17"), 0x02, 0xFF), (0x01FE, 0));
    // Fractional multiplies shift left once; C is the bit shifted out.
    assert_eq!(run(avr_asm!("fmul r16, r17"), 0x80, 0x80), (0x8000, 0)); // 1.0 * 1.0
    assert_eq!(run(avr_asm!("fmul r16, r17"), 0xFF, 0xFF), (0xFC02, C));
    assert_eq!(run(avr_asm!("fmuls r16, r17"), 0x80, 0x80), (0x8000, 0)); // -1.0 * -1.0 overflows
    assert_eq!(run(avr_asm!("fmuls r16, r17"), 0xC0, 0x40), (0xE000, C)); // -0.5 * 0.5
    assert_eq!(run(avr_asm!("fmulsu r16, r17"), 0xC0, 0x80), (0xC000, C)); // -0.5 * 1.0
}

/// An ATmega328P at 16 MHz whose description says it runs AVRe, the
/// instruction set without the multiplies.
fn avre() -> Board {
    let text = ATMEGA328P.replace("instruction_set = \"AVRe+\"", "instruction_set = \"AVRe\"");
    let chip = atmega48::chip(&text).unwrap();
    crystal_for(Box::leak(Box::new(Device::new(&chip, PART).unwrap())), 16_000_000)
}

/// On AVRe the multiplies are not instructions: each faults with its
/// opcode before it changes anything.
///
/// DS40002198B table 5-1: AVRe+ is AVRe "extended with the Multiply (xMULxx)
/// instructions". Atmel-7799E chapter 29, the instruction set summary of the
/// ATmega16U2, which runs AVRe, lists none of them.
#[test]
fn the_multiplies_are_not_instructions_of_avre() {
    for program in [
        avr_asm!("mul r16, r17"),
        avr_asm!("muls r16, r17"),
        avr_asm!("mulsu r16, r17"),
        avr_asm!("fmul r16, r17"),
        avr_asm!("fmuls r16, r17"),
        avr_asm!("fmulsu r16, r17"),
    ] {
        let flash = elf_flash(program);
        let opcode = u32::from(u16::from_le_bytes([flash[0], flash[1]]));
        let mut mcu = load_elf_for(avre(), program);
        mcu.cpu.r[16] = 3;
        mcu.cpu.r[17] = 5;
        let invalid = ComponentFault::InvalidOpcode { pc: 0, opcode };
        assert_eq!(mcu.step(), Err(in_atmega328p(invalid)), "{opcode:#06x}");
        assert_eq!((mcu.cpu.reg16(0), mcu.cpu.pc, mcu.cycles()), (0, 0, 0), "{opcode:#06x}");
    }
}

// ---- programs ----

/// A loop sums one to a hundred in the cycles its instructions take.
///
/// DS40002198B tables 6-69 and 6-117 (LDI, STS), 6-2 and 6-1 (ADD, ADC),
/// 6-49 (DEC) and 6-23 (BRNE: one cycle, two when it branches).
#[test]
fn a_loop_sums_one_to_a_hundred_in_its_documented_cycles() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r24, 0
            ldi r25, 0
            ldi r16, 100
            ldi r17, 0
        top:
            add r24, r16
            adc r25, r17
            dec r16
            brne top
            sts 0x0100, r24
            sts 0x0101, r25
        done:
            rjmp done
        "
    ));
    let cycles = run_to_halt(&mut mcu);
    assert_eq!(mcu.mem.peek(0x0100), Some(0xBA)); // 5050 = 0x13BA
    assert_eq!(mcu.mem.peek(0x0101), Some(0x13));
    // 4 LDI, 100 loops of 5 cycles with the last branch one cycle shorter,
    // two STS of 2 cycles, and the 2-cycle halt.
    assert_eq!(cycles, 4 + (100 * 5 - 1) + 4 + 2);
}

/// avr-libc's `_delay_ms(1000)` at 16 MHz takes 16 000 000 cycles.
///
/// The loop is the one avr-gcc's listing has. The cycles of its
/// instructions are in DS40002198B tables 6-120, 6-94 and 6-23.
#[test]
fn avr_libc_one_second_delay_takes_sixteen_million_cycles() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r18, 0xFF
            ldi r24, 0xD3
            ldi r25, 0x30
        1:  subi r18, 1
            sbci r24, 0
            sbci r25, 0
            brne 1b
            rjmp .
            nop
        done:
            rjmp done
        "
    ));
    assert_eq!(run_to_halt(&mut mcu) - 2, 16_000_000);
}

/// CALL, RCALL and ICALL push the return address, and with RET take the
/// cycles the manual gives.
///
/// DS40002198B tables 6-32, 6-87, 6-58 and 6-88: 4, 3, 3 and 4 cycles with
/// a 16-bit PC. The manual does not give the order of the return address's
/// bytes. Low byte first is what the comparison with simavr checks, as
/// `instr.S` calls and the comparison checks RAM.
#[test]
fn calls_push_the_return_address_and_cost_the_documented_cycles() {
    let elf = avr_asm!(
        "
            call sub                ; 4 cycles
        after_call:
            rcall sub               ; 3 cycles
            ldi r30, pm_lo8(sub)
            ldi r31, pm_hi8(sub)
            icall                   ; 3 cycles
        done:
            rjmp done
            nop
        sub:
            inc r20                 ; 1 + 4 cycles
            ret
        "
    );
    let mut mcu = load_elf(elf);
    mcu.step().unwrap();
    let sub = u32::from(label(elf, "sub"));
    assert_eq!((mcu.cpu.pc, mcu.cycles(), mcu.cpu.sp), (sub, 4, RAM_END - 2));
    // The return address, low byte pushed first, so it sits at the top.
    let [low, high] = label(elf, "after_call").to_le_bytes();
    assert_eq!(mcu.mem.peek(RAM_END), Some(low));
    assert_eq!(mcu.mem.peek(RAM_END - 1), Some(high));

    let cycles = run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 3);
    assert_eq!(mcu.cpu.sp, RAM_END);
    assert_eq!(cycles, (4 + 5) + (3 + 5) + 2 + (3 + 5) + 2);
}

/// A CALL and a RET with their stack in the I/O registers reach the chip
/// once for each byte, and still take the documented cycles.
///
/// DS40002061B section 7.5 has the stack in SRAM, so each is a finding. Once
/// allowed, the core must still get them right.
#[test]
fn a_call_and_a_return_reach_a_stack_in_io_registers_byte_by_byte() {
    let elf = avr_asm!(
        "
            ldi r16, lo8(GPIOR2 + 0x20)     ; SP at GPIOR2's data address
            out SPL, r16
            ldi r16, hi8(GPIOR2 + 0x20)
            out SPH, r16
            ldi r16, 0xFF
            out GPIOR1, r16
            call sub                        ; 4 cycles
        done:
            rjmp done
        sub:
            in r17, GPIOR1
            in r18, GPIOR2
            ret                             ; 1 + 1 + 4 cycles
        "
    );
    let mut mcu = load_elf(elf);
    mcu.sim.allow(FindingKind::StackOutsideRam);
    let cycles = run_to_halt(&mut mcu);
    // The return address, low byte pushed first, to GPIOR2.
    let done = label(elf, "done");
    assert_eq!((mcu.cpu.r[18], mcu.cpu.r[17]), (done as u8, (done >> 8) as u8));
    assert_eq!((mcu.cpu.pc, mcu.cpu.sp), (u32::from(done), 0x4B));
    assert_eq!(cycles, 6 + 4 + 6 + 2);
    // Once for the CALL and once for the RET, each in its first cycle that
    // reaches the stack.
    let times: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.time).collect();
    assert_eq!(times, [mcu.time_of_cycle(6 + 1), mcu.time_of_cycle(6 + 4 + 2 + 1)]);
    assert!(mcu.sim.findings().iter().all(|finding| finding.kind == FindingKind::StackOutsideRam));
}

/// Where [`stack_at`] puts a subroutine that only returns.
const SUB: u16 = 0x40;

/// Run a program that sets SP to `sp`, then does what `reach` writes, then
/// halts. A subroutine at [`SUB`] only returns.
fn stack_at(sp: u16, reach: impl FnOnce(&mut Asm)) -> Result<Stop, Fault> {
    let mut mcu = build(|a| {
        let [low, high] = sp.to_le_bytes();
        a.ldi(16, low).out(0x3D, 16).ldi(16, high).out(0x3E, 16);
        reach(a);
        a.halt();
        while a.here() < SUB {
            a.nop();
        }
        a.ret();
    });
    mcu.run(1_000)
}

/// What a run that reached a stack outside SRAM stops with, if it did.
fn stack_finding(stop: Result<Stop, Fault>) -> Option<(FindingKind, Option<String>, &'static str)> {
    match stop {
        Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) => {
            Some((kind, net, by))
        }
        Ok(Stop::Halted) => None,
        other => panic!("{other:?}"),
    }
}

/// A PUSH with SP below SRAM is a finding.
///
/// DS40002061B section 7.5: the stack "must be set to point above start of
/// the SRAM". On the ATmega328P SRAM starts at 0x0100 (figure 8-3, which
/// section 7.5 calls table 8-3). A PUSH writes where SP points.
#[test]
fn a_push_below_sram_is_a_finding() {
    let push = |a: &mut Asm| {
        a.push(16);
    };
    assert_eq!(
        stack_finding(stack_at(0x00FF, push)),
        Some((FindingKind::StackOutsideRam, None, "an AVR CPU"))
    );
    assert_eq!(stack_finding(stack_at(0x0100, push)), None);
}

/// A POP from below SRAM is a finding.
///
/// DS40002198B section 6.85: "The Stack Pointer is pre-incremented by 1
/// before the POP", so it reads from one above where SP points. DS40002061B
/// section 7.5 has the stack above the start of SRAM.
#[test]
fn a_pop_below_sram_is_a_finding() {
    let pop = |a: &mut Asm| {
        a.pop(16);
    };
    assert!(stack_finding(stack_at(0x00FE, pop)).is_some());
    assert_eq!(stack_finding(stack_at(0x00FF, pop)), None);
}

/// A CALL or RCALL with one byte of stack left in SRAM is a finding.
///
/// It pushes two bytes, and the second is below SRAM (DS40002061B section
/// 7.5).
#[test]
fn a_call_with_one_byte_of_stack_left_is_a_finding() {
    let call = |a: &mut Asm| {
        a.call(SUB);
    };
    let rcall = |a: &mut Asm| {
        let offset = SUB.wrapping_sub(a.here() + 1);
        a.word(0xD000 | (offset & 0x0FFF));
    };
    assert!(stack_finding(stack_at(0x0100, call)).is_some());
    assert!(stack_finding(stack_at(0x0100, rcall)).is_some());
    assert_eq!(stack_finding(stack_at(0x0101, call)), None);
    assert_eq!(stack_finding(stack_at(0x0101, rcall)), None);
}

/// A RET or RETI that pops from below SRAM is a finding.
///
/// It pops two bytes, and the first is below SRAM here (DS40002061B section
/// 7.5).
#[test]
fn a_return_from_below_sram_is_a_finding() {
    let ret = |a: &mut Asm| {
        a.ret();
    };
    let reti = |a: &mut Asm| {
        a.reti();
    };
    assert!(stack_finding(stack_at(0x00FE, ret)).is_some());
    assert!(stack_finding(stack_at(0x00FE, reti)).is_some());
}

/// A PUSH onto the CPU's own registers is a finding.
///
/// They are below SRAM too (DS40002061B section 7.5, figure 8-3).
#[test]
fn a_push_onto_the_registers_is_a_finding() {
    let push = |a: &mut Asm| {
        a.push(16);
    };
    assert!(stack_finding(stack_at(0x001F, push)).is_some());
}

/// An interrupt entry with SP below SRAM is a finding, and once allowed it
/// still enters the handler.
///
/// DS40002061B section 7.7.1: the entry pushes the return address. With the
/// stack in the I/O registers, the chip sees the two pushes and acknowledges
/// the interrupt.
#[test]
fn an_interrupt_entry_below_sram_is_a_finding() {
    let elf = avr_asm!(
        "
            jmp start
            .org 0x40                   ; TIMER0 OVF
            reti
        start:
            ldi r16, lo8(GPIOR2 + 0x20)
            out SPL, r16
            ldi r16, hi8(GPIOR2 + 0x20)
            out SPH, r16
            ldi r16, 1
            sts TIMSK0, r16
            out TCCR0B, r16
            sei
        wait:
            rjmp wait
        "
    );
    let stop = load_elf(elf).run(1_000);
    assert!(matches!(
        stop,
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::StackOutsideRam, .. },
            ..
        })
    ));
    let mut mcu = load_elf(elf);
    mcu.sim.allow(FindingKind::StackOutsideRam);
    let _ = mcu.run(2_000);
    // The overflow at 256 is taken, and its RETI pops from the I/O registers
    // too, every time.
    let findings = mcu.sim.findings().len();
    assert!(findings >= 2 && findings.is_multiple_of(2), "{findings} findings");
    assert_eq!(mcu.cpu.sp, 0x4B);
}

/// JMP, IJMP and RETI go where they point in the cycles the manual gives,
/// and RETI sets I.
///
/// DS40002198B tables 6-62, 6-59 and 6-89: 3, 2 and 4 cycles. Section 6.89:
/// "the Global Interrupt Enable bit is set".
#[test]
fn jumps_and_reti_take_their_documented_cycles() {
    let elf = avr_asm!(
        "
            jmp target              ; 3 cycles
        done:
            rjmp done
            nop
        target:
            ldi r30, pm_lo8(pushes)
            ldi r31, pm_hi8(pushes)
            ijmp                    ; 2 cycles
            nop
            nop
        pushes:
            ldi r16, pm_lo8(done)   ; the return address, low byte first
            push r16
            ldi r16, pm_hi8(done)
            push r16
            reti                    ; 4 cycles
        "
    );
    let mut mcu = load_elf(elf);
    let cycles = run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.pc, u32::from(label(elf, "done")));
    assert!(mcu.cpu.flag(I), "RETI sets the interrupt flag");
    assert_eq!(cycles, 3 + 4 + (1 + 2 + 1 + 2) + 4 + 2);
}

/// A skip costs one cycle more for each word it skips.
///
/// DS40002198B tables 6-48, 6-100 and 6-101: 1 cycle without a skip, 2 for
/// a one-word instruction and 3 for a two-word one.
#[test]
fn skips_cost_one_extra_cycle_per_skipped_word() {
    let cycles_of = |program: &[u8]| {
        let mut mcu = load_elf(program);
        mcu.cpu.r[17] = 0x01;
        mcu.step().unwrap();
        (mcu.cpu.pc, mcu.cycles())
    };
    // Not skipped.
    assert_eq!(cycles_of(avr_asm!("sbrc r17, 0\n nop")), (1, 1));
    // Skipping a one-word instruction.
    assert_eq!(cycles_of(avr_asm!("sbrs r17, 0\n nop")), (2, 2));
    assert_eq!(cycles_of(avr_asm!("cpse r16, r16\n nop")), (2, 2));
    // Skipping a two-word instruction.
    assert_eq!(cycles_of(avr_asm!("sbrs r17, 0\n call 0")), (3, 3));
    assert_eq!(cycles_of(avr_asm!("sbrc r17, 1\n jmp 0")), (3, 3));
    assert_eq!(cycles_of(avr_asm!("sbrs r17, 0\n lds r0, 0x100")), (3, 3));
    assert_eq!(cycles_of(avr_asm!("sbrs r17, 0\n sts 0x100, r0")), (3, 3));
    assert_eq!(cycles_of(avr_asm!("cpse r16, r17\n nop")), (1, 1));
}

/// A branch takes two cycles when it branches and one when it does not, and
/// RJMP wraps around the end of flash.
///
/// DS40002198B tables 6-14, 6-23 and 6-10: 1 or 2 cycles. Table 6-90: RJMP
/// takes 2. Section 6.90 gives PC ← PC + k + 1, and the ATmega328P's PC "is
/// 11/12/13/14 bits wide" (DS40002061B section 8.2), so the sum wraps.
#[test]
fn branches_take_two_cycles_when_taken() {
    // `.` is the byte address after the branch, 2, so `.+18` is byte 20, word
    // 10.
    let run = |program: &[u8], sreg: u8| {
        let mut mcu = load_elf(program);
        mcu.cpu.sreg = sreg;
        mcu.step().unwrap();
        (mcu.cpu.pc, mcu.cycles())
    };
    assert_eq!(run(avr_asm!("breq .+18"), Z), (10, 2));
    assert_eq!(run(avr_asm!("breq .+18"), 0), (1, 1));
    assert_eq!(run(avr_asm!("brne .+18"), 0), (10, 2));
    assert_eq!(run(avr_asm!("brbs 0, .+126"), C), (64, 2)); // furthest forward
    assert_eq!(run(avr_asm!("rjmp .+4094"), 0), (2048, 2));
    // Backward jumps wrap around the end of flash.
    let mut mcu = load_elf(avr_asm!("rjmp .-4"));
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.pc, 0x3FFF);
}

/// The pointer addressing modes, with pre-decrement, post-increment and
/// displacement, reach the addresses the manual gives.
///
/// DS40002198B sections 3.5 to 3.8, and 6.66 to 6.68 and 6.114 to 6.116.
#[test]
fn pointer_addressing_modes_copy_and_reverse_a_block() {
    let mut mcu = load_elf(avr_asm!(
        "
            ; Write 1..=4 to 0x0100 through X with post-increment.
            ldi r26, 0x00
            ldi r27, 0x01
            ldi r16, 1
        fill:
            st X+, r16
            inc r16
            cpi r16, 5
            brne fill
            ; Copy it reversed to 0x0200: read with -X, write with Y+.
            ldi r28, 0x00
            ldi r29, 0x02
            ldi r17, 4
        copy:
            ld r0, -X
            st Y+, r0
            dec r17
            brne copy
            ; Displacement and the remaining modes.
            ldi r30, 0x00
            ldi r31, 0x02
            ldd r1, Z+3
            std Z+8, r1     ; [0x0208] = [0x0203]
            ldd r2, Y+0
            std Y+63, r2    ; Y is 0x0204: [0x0243] = [0x0204]
            ld r3, Z+
            ld r4, Z+
            st -Z, r3       ; swaps via Z
            ld r5, X
            st -Y, r5
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    let ram = |addr| mcu.mem.peek(addr).unwrap();
    assert_eq!([ram(0x100), ram(0x101), ram(0x102), ram(0x103)], [1, 2, 3, 4]);
    assert_eq!([ram(0x200), ram(0x202), ram(0x203)], [4, 2, 1]);
    assert_eq!(ram(0x208), 1);
    assert_eq!(ram(0x243), 0);
    // Z+ read 4 then 3 and ended at 0x0202; -Z stored r3 = 4 at 0x0201.
    assert_eq!(ram(0x201), 4);
    assert_eq!(mcu.cpu.reg16(30), 0x0201);
    // X is back at 0x0100; -Y stored [0x0100] at 0x0203.
    assert_eq!(mcu.cpu.reg16(26), 0x0100);
    assert_eq!(ram(0x203), 1);
    assert_eq!(mcu.cpu.reg16(28), 0x0203);
}

/// LPM reads a byte of flash at the byte address in Z, in three cycles, and
/// LPM Z+ increments Z.
///
/// DS40002198B section 6.72, table 6-72. Section 3.9: "For LPM, the LSb
/// selects low byte if cleared (LSb == 0) or high byte if set (LSb == 1)."
#[test]
fn lpm_reads_bytes_from_flash() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r30, lo8(data)  ; byte address 16, word 8
            ldi r31, hi8(data)
            lpm
            lpm r1, Z
            lpm r2, Z+
            lpm r3, Z+
            lpm r4, Z
        done:
            rjmp done
        data:
            .word 0xBEEF, 0x1234
        "
    ));
    assert_eq!(mcu.cpu.pc, 0);
    let cycles = run_to_halt(&mut mcu);
    assert_eq!(&mcu.cpu.r[0..5], &[0xEF, 0xEF, 0xEF, 0xBE, 0x34]);
    assert_eq!(mcu.cpu.reg16(30), 18);
    assert_eq!(cycles, 2 + 5 * 3 + 2);
}

/// SREG, SPL and SPH are I/O registers, and the registers are in data
/// space too.
///
/// DS40002061B section 7.3.1: SREG is at 0x3F (0x5F). Section 7.5.1: SPH
/// and SPL are at 0x3E and 0x3D. Section 8.3: the 32 registers are the
/// first 32 data addresses (figure 8-3). Section 7.5: SP's initial value is
/// RAMEND.
#[test]
fn stack_pointer_and_status_register_are_reachable_as_io() {
    // The start-up sequence of every avr-gcc program.
    let mut mcu = load_elf(avr_asm!(
        "
            eor r1, r1
            out SREG, r1
            ldi r28, 0xFF
            ldi r29, 0x04
            out SPH, r29
            out SPL, r28
            sei
            in r16, SREG
            in r17, SPL
            in r18, SPH
            push r16
            pop r19
            lds r20, 0x005F     ; SREG through its data address
            sts 0x001F, r20     ; r31 through its data address
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.cpu.sp, RAM_END, "SP resets to the end of RAM");
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.sp, 0x04FF);
    // Writing zero to SREG cleared the Z flag that EOR had set.
    assert_eq!(mcu.cpu.r[16], I);
    assert_eq!((mcu.cpu.r[17], mcu.cpu.r[18]), (0xFF, 0x04));
    assert_eq!(mcu.cpu.r[19], I);
    assert_eq!(mcu.mem.peek(0x04FF), Some(I));
    assert_eq!(mcu.cpu.r[31], I);
}

/// MOVW copies a pair of registers.
///
/// DS40002198B section 6.76.
#[test]
fn movw_copies_register_pairs() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r28, 0x34
            ldi r29, 0x12
            movw r24, r28
            movw r0, r24
            mov r5, r29
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.reg16(24), 0x1234);
    assert_eq!(mcu.cpu.reg16(0), 0x1234);
    assert_eq!(mcu.cpu.r[5], 0x12);
}

// ---- I/O and faults ----

/// An I/O write takes effect at the edge that ends the cycle it happens in,
/// and a two-cycle instruction writes in its second cycle.
///
/// DS40002061B section 14.2.4: OUT sets the synchroniser's latch at the
/// positive edge of the clock that ends it (figure 14-4). Section 8.3.1:
/// a data memory access takes two cycles (figure 8-4). Each kind of I/O
/// instruction is seen on port B's pins.
#[test]
fn io_writes_take_effect_at_the_end_of_their_cycle() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0xFF
            out DDRB, r16           ; write in cycle 1: outputs, low, at edge 2
            sbi PORTB, PORTB5       ; cycles 2..4, write in 3
            ldi r16, 0x03
            out PORTB, r16          ; write in 5
            sbi PORTB, PORTB5       ; start at 6, write in 7
            cbi PORTB, PORTB0       ; start at 8, write in 9
            sbic PORTB, PORTB5      ; cycle 10, not skipped
            nop
            sbis PORTB, PORTB5      ; cycle 12, skipped
            nop
            in r17, PORTB           ; cycle 14
            sts PORTB + 0x20, r0    ; PORTB in data space: starts at 15, write in 16
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[17], 0x22);
    let history = |name| {
        let net = mcu.pin(name).unwrap();
        let edge = |time: Time| time.as_ps() / 62_500; // 16 MHz
        mcu.nets().history(net).iter().map(|&(time, level)| (edge(time), level)).collect::<Vec<_>>()
    };
    use Level::{Floating, High, Low};
    assert_eq!(
        history("PB5"),
        [(0, Floating), (2, Low), (4, High), (6, Low), (8, High), (17, Low)]
    );
    assert_eq!(history("PB0"), [(0, Floating), (2, Low), (6, High), (10, Low)]);
    assert_eq!(history("PB1"), [(0, Floating), (2, Low), (6, High), (17, Low)]);
}

/// A register without a model is a fault that names it, rather than plain
/// memory that could make broken firmware look like it works.
#[test]
fn unmodelled_io_registers_are_faults() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0x87
            sts ADCSRA, r16         ; start the ADC
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Err(in_atmega328p(ComponentFault::Unmodelled { what: "ADCSRA" })));
    let mut mcu = load_elf(avr_asm!("in r16, ACSR ; through the I/O space"));
    assert_eq!(mcu.run(100), Err(in_atmega328p(ComponentFault::Unmodelled { what: "ACSR" })));
    let mut mcu = load_elf(avr_asm!("in r16, 0x00 ; data address 0x20: reserved"));
    let reserved = ComponentFault::Unmodelled { what: "a reserved I/O register" };
    assert_eq!(mcu.run(100), Err(in_atmega328p(reserved)));

    // Opting in, for comparing against simulators that do this, makes them
    // plain memory.
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0x87
            sts ADCSRA, r16
            sbi 0x00, 3
            lds r17, ADCSRA
            in r18, 0x00
        done:
            rjmp done
        "
    ));
    mcu.mem.unmodelled_io_as_memory();
    run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[17], mcu.cpu.r[18]), (0x87, 0x08));
}

/// DS40002061B section 8.5.1: the general purpose I/O registers store
/// anything, and GPIOR0 is bit-accessible.
#[test]
fn general_purpose_io_registers_store_anything() {
    let mut mcu = load_elf(avr_asm!(
        "
            sbi GPIOR0, 5
            ldi r16, 0x5A
            out GPIOR1, r16
            ldi r16, 0xA5
            sts GPIOR2 + 0x20, r16  ; through its data address
            in r17, GPIOR0
            in r18, GPIOR1
            lds r19, GPIOR2 + 0x20
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[17], mcu.cpu.r[18], mcu.cpu.r[19]), (0x20, 0x5A, 0xA5));
}

/// A debugger reaches SRAM directly and the I/O registers through their
/// peripherals, and a register without a model is the same fault as when
/// the firmware touches it.
#[test]
fn a_debugger_reads_and_writes_sram_and_registers() {
    let mut mcu = load_elf(avr_asm!("done: rjmp done"));
    mcu.write(0x0200, Size::Half, 0x1234).unwrap();
    assert_eq!((mcu.mem.peek(0x0200), mcu.mem.peek(0x0201)), (Some(0x34), Some(0x12)));
    assert_eq!(mcu.read(0x0200, Size::Half), Ok(0x1234));

    mcu.write(0x003E, Size::Byte, 0xA5).unwrap(); // GPIOR0
    assert_eq!(mcu.read(0x003E, Size::Byte), Ok(0xA5));

    let fault = in_atmega328p(ComponentFault::Unmodelled { what: "ADCSRA" });
    assert_eq!(mcu.read(0x007A, Size::Byte), Err(fault));
    let fault = in_atmega328p(ComponentFault::BadDataAddress { addr: 0x0900 });
    assert_eq!(mcu.read(0x0900, Size::Byte), Err(fault));
}

/// A chip can move to another thread. This test fails to compile if not.
#[test]
fn the_chip_is_send() {
    fn send<T: Send>() {}
    send::<Mcu>();
}

/// Loading firmware again resets the core, but the chip's time goes on:
/// the simulation around it cannot go back.
#[test]
fn reloading_firmware_keeps_the_time() {
    let program = parse_elf(
        avr_asm!(
            "
            nop
            nop
        done:
            rjmp done
        "
        ),
        EM_AVR,
    )
    .unwrap();
    let mut mcu = crystal(16_000_000).build().unwrap();
    mcu.load(&program).unwrap();
    let cycles = run_to_halt(&mut mcu);
    assert!(cycles > 0);
    mcu.load(&program).unwrap();
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (0, cycles));
}

#[test]
fn faults_stop_execution_at_the_faulting_instruction() {
    // Running into erased flash.
    let mut mcu = load_elf(avr_asm!("nop"));
    let erased = in_atmega328p(ComponentFault::InvalidOpcode { pc: 1, opcode: 0xFFFF });
    assert_eq!(mcu.run(100), Err(erased.clone()));
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (1, 1));
    assert_eq!(mcu.step(), Err(erased));

    // Reserved encodings.
    for opcode in [0x0001, 0x9003, 0x9204, 0x9404, 0x940B, 0x9419, 0x95F8, 0xF808, 0xFE08] {
        assert_eq!(
            mcu_with(&[opcode]).step(),
            Err(in_atmega328p(ComponentFault::InvalidOpcode { pc: 0, opcode: u32::from(opcode) })),
            "{opcode:#06x}"
        );
    }

    // Real instructions that are not modelled yet.
    for (opcode, what) in [(0x9598, "BREAK"), (0x95E8, "SPM")] {
        let fault = in_atmega328p(ComponentFault::Unsupported { pc: 0, what });
        assert_eq!(mcu_with(&[opcode]).step(), Err(fault));
    }

    // Data access past the end of RAM.
    let mut mcu = load_elf(avr_asm!(
        "
            nop
            sts RAMEND + 1, r0
        "
    ));
    assert_eq!(mcu.run(100), Err(in_atmega328p(ComponentFault::BadDataAddress { addr: 0x0900 })));
    assert_eq!(mcu.cpu.pc, 1);

    // LPM past the end of flash.
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r30, 0x00
            ldi r31, 0x80           ; byte 0x8000, word 0x4000
            lpm
        "
    ));
    let fault = in_atmega328p(ComponentFault::BadProgramAddress { word_addr: 0x4000 });
    assert_eq!(mcu.run(100), Err(fault));
}

#[test]
fn run_stops_at_the_cycle_limit() {
    let mut mcu = load_elf(avr_asm!(
        "
        1:  nop
            rjmp 1b
        "
    ));
    assert_eq!(mcu.run(30), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 30);
}

// ---- interrupts, Timer0 and sleep ----
//
// The expected cycle numbers below are worked out by hand from the timing
// rules stated in timer.rs. They check that the machine applies those rules
// consistently, not that the rules match silicon.

// The programs with interrupts leave the vectors they do not use erased,
// so that a stray interrupt faults.

/// A timer overflow interrupt reaches its vector four cycles after the flag
/// is raised.
///
/// DS40002061B section 7.7.1: "The interrupt execution response for all the
/// enabled AVR interrupts is four clock cycles minimum." Microchip's
/// simulator core agrees.
#[test]
fn timer_overflow_interrupt_arrives_on_the_expected_cycle() {
    let elf = avr_asm!(
        "
            jmp main
            .org 4 * TIMER0_OVF_vect_num, 0xff
        ovf_vector:
            jmp overflow
            .org _VECTORS_SIZE, 0xff
        overflow:
            inc r20
            reti
        main:
            ldi r16, 1 << CS00      ; 3..4
            out TCCR0B, r16         ; 4..5: the timer runs from edge 5, so TCNT0 = cycle - 5
            sts TIMSK0, r16         ; 5..7: overflow interrupt enabled
            sei                     ; 7..8
        done:
            rjmp done               ; 8..10, 10..12, ...: instruction boundaries on even cycles
        "
    );
    let mut mcu = load_elf(elf);
    let vector = label(elf, "ovf_vector");
    // The counter reaches 0xFF at cycle 260 and wraps at edge 261, raising
    // the flag. The interrupt logic sees it from 262, which is a boundary of
    // the idle loop. The handler starts 3 cycles after that boundary, 4
    // after the flag: DS40002061B section 7.7.1, "four clock cycles
    // minimum", and Microchip's simulator core agrees.
    step_to(&mut mcu, vector);
    assert_eq!(mcu.cycles(), 265);
    assert_eq!(mcu.cpu.sp, RAM_END - 2);
    assert!(!mcu.cpu.flag(I), "interrupts are disabled inside the handler");
    let cycles = mcu.cycles();
    let peripherals = &mcu.chip.io.peripherals;
    let timer0 = peripherals.find("TC0").unwrap();
    let timer0 = peripherals.typed::<Async<Timer8>>(timer0);
    let requests = timer0.regs(|timer| timer.interrupts(cycles + 1));
    assert_eq!(requests, 0, "taking the vector clears the flag");

    // Handler: jmp (3), inc (1), reti (4) -> back in the loop at 274. The
    // next overflow is at 261 + 256 = 517, taken at boundary 518.
    step_to(&mut mcu, vector);
    assert_eq!(mcu.cycles(), 522);
    assert_eq!(mcu.cpu.r[20], 1);

    // From here it repeats every 256 cycles. The run ends just as the
    // handler is entered for the 1002nd time, before its increment.
    assert_eq!(mcu.run(256 * 1000), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 522 + 256 * 1000);
    assert_eq!(mcu.cpu.pc, u32::from(vector));
    assert_eq!(mcu.cpu.r[20], (1 + 1000) as u8);
}

/// One instruction runs after SEI and after RETI before a pending interrupt
/// is served.
///
/// DS40002061B section 7.7: "the instruction following SEI will be executed
/// before any pending interrupts", and after an interrupt the AVR "will
/// always return to the main program and execute one more instruction
/// before any pending interrupt is served". Section 7.7 also gives the
/// priority: "The lower the address the higher is the priority level."
#[test]
fn one_instruction_runs_after_sei_and_after_reti() {
    let mut mcu = load_elf(avr_asm!(
        "
            jmp main
            .org 4 * TIMER0_COMPA_vect_num, 0xff
            jmp compare
            .org 4 * TIMER0_OVF_vect_num, 0xff
            jmp overflow
            .org _VECTORS_SIZE, 0xff
        compare:
            inc r20
            reti
        overflow:                   ; record r21 the first time only
            sbrs r25, 0
            mov r23, r21
            ldi r25, 1
            reti
        main:
            ldi r16, 1 << CS00
            out TCCR0B, r16
            ldi r16, (1 << OCIE0A) | (1 << TOIE0)
            sts TIMSK0, r16         ; compare-A and overflow
            ldi r17, 100            ; wait until both flags are raised: more than 256 cycles
        1:  dec r17
            brne 1b
            sei
            inc r21
            inc r21
            inc r21
            inc r21
            cli
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    // sei, one instruction (r21 = 1), compare-A handler (higher priority),
    // reti, one instruction (r21 = 2), overflow handler.
    assert_eq!(mcu.cpu.r[20], 1);
    assert_eq!(mcu.cpu.r[23], 2);
    assert_eq!(mcu.cpu.r[21], 4);
}

/// Polling TIFR0 sees the overflow flag in the cycle it is raised.
///
/// DS40002061B section 15.7.1: TOV0 "will be set in the same timer clock
/// cycle as the TCNT0 becomes zero". Section 8.5: SBI on TIFR0 clears only
/// TOV0.
#[test]
fn polling_the_overflow_flag_sees_it_in_the_cycle_it_is_raised() {
    let mut mcu = load_elf(avr_asm!(
        "
            jmp 1f                  ; 0..3
        1:  ldi r16, 1 << CS00
            out TCCR0B, r16         ; TCNT0 = cycle - 5
        2:  sbis TIFR0, TOV0        ; reads at 5, 8, 11, ...
            rjmp 2b
            sbi TIFR0, TOV0         ; clear the overflow flag only
            in r18, TIFR0
            in r19, TCNT0
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    // The flag is raised at 261. The first poll at or after that is at 263:
    // skip (2 cycles), sbi (2), in (1) at 267, in (1) at 268.
    assert_eq!(mcu.cycles(), 269 + 2);
    assert_eq!(mcu.cpu.r[18], 0x06, "the compare flags (OCR = 0) are untouched by sbi");
    assert_eq!(mcu.cpu.r[19], ((268 - 5) % 256) as u8);
}

/// A CPU asleep in idle mode wakes at the interrupt, takes it, and carries
/// on after SLEEP.
///
/// DS40002061B section 7.7.1: asleep, the response "is increased by four
/// clock cycles". Section 10.1: "If an enabled interrupt occurs while the
/// MCU is in a sleep mode, the MCU wakes up. The MCU is then halted for
/// four cycles in addition to the start-up time, executes the interrupt
/// routine, and resumes execution from the instruction following SLEEP."
#[test]
fn sleep_skips_straight_to_the_wake_up_interrupt() {
    let elf = avr_asm!(
        "
            jmp main
            .org 4 * TIMER0_OVF_vect_num, 0xff
        ovf_vector:
            jmp overflow
            .org _VECTORS_SIZE, 0xff
        overflow:
            reti
        main:
            ldi r16, (1 << CS02) | (1 << CS00)  ; clk/1024
            out TCCR0B, r16
            ldi r16, 1
            sts TIMSK0, r16         ; the overflow interrupt
            out SMCR, r16           ; idle mode, sleep enabled
            sei
            sleep
            inc r21
            cli
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf(elf);
    // The timer counts at multiples of 1024, so it overflows at 256 * 1024.
    // The interrupt is visible one cycle later. The response takes four
    // cycles from the flag (DS40002061B section 7.7.1) and waking four more.
    step_to(&mut mcu, label(elf, "ovf_vector"));
    assert_eq!(mcu.cycles(), 256 * 1024 + 4 + 4);
    assert!(!mcu.cpu.sleeping);
    assert_eq!(mcu.cpu.r[21], 0);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline), "the timer still has an overflow to come");
    assert_eq!(mcu.cpu.r[21], 1, "execution resumes after the sleep instruction");
    // With interrupts off, that overflow only sets its flag. After that
    // nothing can change any more.
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    assert_eq!(mcu.cycles() / (256 * 1024), 2);
}

/// SLEEP does nothing without SE.
///
/// DS40002061B section 10.11.1: "The SE bit must be written to logic one to
/// make the MCU enter the sleep mode when the SLEEP instruction is
/// executed." Asleep with interrupts off, nothing can wake the CPU.
#[test]
fn sleep_needs_the_enable_bit() {
    // Without the sleep-enable bit, SLEEP is a one-cycle no-op.
    let mut mcu = load_elf(avr_asm!(
        "
            sleep
            inc r21
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[21], mcu.cycles()), (1, 4));

    // Asleep with interrupts disabled: nothing can wake it.
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 1 << SE
            out SMCR, r16
            sleep
            inc r21
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert!(mcu.cpu.sleeping);
    assert_eq!((mcu.cpu.r[21], mcu.cycles()), (0, 3));
}

#[test]
fn reserved_timer_modes_stop_the_run() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 1 << WGM02
            out TCCR0B, r16         ; mode 4, reserved
        "
    ));
    let what = "a reserved waveform generation mode of an 8-bit timer (WGMn2:0)";
    let fault = PeripheralFault::Undefined { what };
    assert_eq!(mcu.run(100), Err(in_atmega328p(in_peripheral("TC0", fault))));
    assert_eq!(mcu.cpu.pc, 1);
}

#[test]
fn simulation_time_follows_the_cpu_clock() {
    use microsim_core::sim::Time;
    let mut mcu = load_elf(avr_asm!(
        "
        1:  nop
            nop
            rjmp 1b                 ; 4 cycles per iteration
        "
    ));
    assert_eq!(mcu.now(), Time::ZERO);
    assert_eq!(mcu.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 16_000);
    assert_eq!(mcu.now(), Time::from_ms(1));
    assert_eq!(mcu.time_of_cycle(1), Time::from_ps(62_500));
}

// ---- I/O ports and nets ----

use microsim_core::chip::oscillator::{Pins, add_crystal};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Element, Level};
use microsim_core::units::{Capacitance, Resistance};

/// Time of a CPU cycle at 16 MHz.
fn cycle(n: u64) -> Time {
    Time::from_ps(n * 62_500)
}

/// An output pin changes at the edge that ends the cycle that writes it.
///
/// DS40002061B section 14.2.4, figure 14-4: OUT changes the pin at the end
/// of its cycle. Section 14.2.1: with DDxn cleared and PORTxn set, the pin
/// has its pull-up.
#[test]
fn output_pins_change_at_the_end_of_the_writing_cycle() {
    let mut mcu = load_elf(avr_asm!(
        "
            sbi DDRB, DDB5          ; 0..2: output, low
            sbi PORTB, PORTB5       ; 2..4: high
            cbi PORTB, PORTB5       ; 4..6: low
            sbi PINB, PINB5         ; 6..8: writing 1 to PINB toggles the pin
            cbi PINB, PINB5         ; 8..10: no effect
            cbi DDRB, DDB5          ; 10..12: input again, with PORTB5 still set: pull-up
            cbi PORTB, PORTB5       ; 12..14: plain input
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let pb5 = mcu.pin("PB5").unwrap();
    assert_eq!(mcu.nets().name(pb5), "PB5");
    assert_eq!(
        mcu.nets().history(pb5),
        [
            (Time::ZERO, Level::Floating),
            (cycle(2), Level::Low),
            (cycle(4), Level::High),
            (cycle(6), Level::Low),
            (cycle(8), Level::High), // and it stays high through the pull-up
            (cycle(14), Level::Floating),
        ]
    );
    // No other pin moved.
    assert_eq!(mcu.nets().history(mcu.pin("PB4").unwrap()).len(), 1);
    assert!(mcu.pin("PA0").is_err());
    assert!(mcu.pin("PB8").is_err());
}

/// Reading a pin right after writing it gives the old level, and one
/// instruction later the new one.
///
/// DS40002061B section 14.2.4: "When reading back a software assigned pin
/// value, a nop instruction must be inserted as indicated in Figure 14-4."
#[test]
fn pin_reads_lag_writes_by_one_instruction() {
    // The internal RC oscillator, which leaves all of port B to the port.
    let rc = Board::new(atmega328p::device()).skip_start_up();
    let mut mcu = load_elf_for(
        rc,
        avr_asm!(
            "
            ldi r16, 0xFF
            out DDRB, r16           ; all outputs, low from edge 2
            ldi r16, 0xA5
            out PORTB, r16          ; pins change at edge 4
            in r17, PINB            ; cycle 4: sampled half a cycle before edge 4
            in r18, PINB            ; cycle 5: sampled after the change
            in r19, PORTB           ; the register itself has no delay
        done:
            rjmp done
        "
        ),
    );
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[17], 0x00);
    assert_eq!(mcu.cpu.r[18], 0xA5);
    assert_eq!(mcu.cpu.r[19], 0xA5);
}

/// A pin reads low up to VIL and high from VIH, as parts of VCC, and a
/// level between the two is a finding. From 2.4 V to 5.5 V, VIL is 0.3 VCC
/// and VIH 0.6 VCC.
///
/// DS40002061B table 30-1, VIL and VIH, and notes 1 and 2: "Max" and
/// "Min" are the highest and lowest values where the pin is ensured to be
/// read as low and high.
#[test]
fn from_2v4_a_pin_reads_low_up_to_0v3_of_vcc_and_high_from_0v6_of_vcc() {
    let unknown = vec![FindingKind::UnknownInput];
    let read = |supply, pin| read_pd2(crystal(16_000_000), supply, pin);
    assert_eq!(read(5.0, 1.5), (false, vec![]));
    assert_eq!(read(5.0, 2.0), (false, unknown.clone()));
    assert_eq!(read(5.0, 2.9), (false, unknown.clone()));
    assert_eq!(read(5.0, 3.0), (true, vec![]));
    assert_eq!(read(2.4, 0.72), (false, vec![]));
    assert_eq!(read(2.4, 1.44), (true, vec![]));
}

/// From 1.8 V to 2.4 V, VIL is 0.2 VCC and VIH 0.7 VCC.
///
/// DS40002061B table 30-1, VIL and VIH.
#[test]
fn below_2v4_a_pin_reads_low_up_to_0v2_of_vcc_and_high_from_0v7_of_vcc() {
    let unknown = vec![FindingKind::UnknownInput];
    let read = |supply, pin| read_pd2(crystal(16_000_000), supply, pin);
    assert_eq!(read(2.0, 0.4), (false, vec![]));
    assert_eq!(read(2.0, 0.5), (false, unknown.clone()));
    assert_eq!(read(2.0, 1.3), (false, unknown.clone()));
    assert_eq!(read(2.0, 1.4), (true, vec![]));
}

/// Below the lowest supply the datasheet gives VIL and VIH for, nothing
/// says how a pin reads, so a driven pin reads as a level nobody knows.
#[test]
fn below_1v8_a_driven_pin_is_a_finding() {
    let read = read_pd2(crystal(16_000_000), 1.5, 1.5);
    assert_eq!(read, (false, vec![FindingKind::UnknownInput]));
}

/// A part on a supply that nothing connects to the chip's drives a pin the
/// chip cannot read: it floats.
#[test]
fn a_pin_driven_from_rails_that_nothing_connects_to_the_chips_floats() {
    let mut mcu = build(|a| {
        a.input(20, 0x09).halt();
    });
    let part = mcu.sim.add_rails("PART VCC", "PART GND");
    let pd2 = mcu.pin("PD2").unwrap();
    let output =
        mcu.sim.build_component("U2", None).on(part).add_driver(pd2, Electrical::PLACEHOLDER);
    mcu.drive(output, Drive::High);
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let kinds: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.kind).collect();
    assert_eq!((mcu.cpu.r[20], kinds), (0, vec![FindingKind::FloatingInput]));
}

/// A resistor on a pin says that the board means something by it, as another
/// driver does. With nothing at its other end the pin floats.
#[test]
fn a_pin_with_a_resistor_to_a_floating_net_is_a_finding() {
    let mut mcu = build(|a| {
        a.input(20, 0x09).halt();
    });
    let ends = [mcu.pin("PD2").unwrap(), mcu.sim.add_net("OPEN")];
    let resistance = Resistance::from_ohms(1_000);
    let mut r1 = mcu.sim.build_component("R1", None);
    r1.add_element(Element::Resistor { ends, resistance });
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let found: Vec<_> = mcu.sim.findings().iter().map(|found| (found.kind, found.net)).collect();
    assert_eq!(found, [(FindingKind::FloatingInput, Some(ends[0]))]);
}

/// A level driven from outside reaches PINx through the synchroniser.
///
/// DS40002061B section 14.2.4, figure 14-3: a change "will be delayed
/// between ½ and 1½ system clock period depending upon the time of
/// assertion".
#[test]
fn external_drivers_are_read_through_the_synchroniser() {
    let mut mcu = load_elf(avr_asm!(
        "
        1:  sbis PIND, PIND2        ; reads at cycles 0, 3, 6, ...
            rjmp 1b
            in r20, PIND
        done:
            rjmp done
        "
    ));
    let pd2 = mcu.pin("PD2").unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let button = mcu.nets_mut().add_driver(pd2, bench, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::Low);

    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 100, "stopped in the middle of the poll loop");
    mcu.drive(button, Drive::High);

    // The change at cycle 100 is first captured for a read in cycle 101.
    // The next poll is at 102: skip (2 cycles), in (1), halt (2).
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cycles(), 102 + 2 + 1 + 2);
    assert_eq!(mcu.cpu.r[20], 0x04, "the other pins float and read as low");
}

/// A pull-up loses to a switch to ground, and an output driving high
/// against a closed switch is a short circuit.
///
/// DS40002061B section 14.2.1: with DDxn cleared and PORTxn set, "the pull-up
/// resistor is activated". Section 14.2.4: PINx reads the pin.
#[test]
fn a_pull_up_loses_to_a_switch_and_an_output_shorts_against_one() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, (1 << PORTD3) | (1 << PORTD2)
            out PORTD, r16          ; pull-ups on PD2 and PD3
            nop
            in r20, PIND
            sbi DDRD, DDD3          ; PD3 becomes an output driving high
        done:
            rjmp done
        "
    ));
    let pd2 = mcu.pin("PD2").unwrap();
    let pd3 = mcu.pin("PD3").unwrap();
    // A switch to ground on PD2, closed, and another on PD3, open for now.
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let switch2 = mcu.nets_mut().add_driver(pd2, bench, Electrical::PLACEHOLDER);
    let switch3 = mcu.nets_mut().add_driver(pd3, bench, Electrical::PLACEHOLDER);
    mcu.drive(switch2, Drive::Low);

    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.nets().level(pd2), Level::Low, "the switch wins over the pull-up");
    assert_eq!(mcu.nets().level(pd3), Level::High);
    assert_eq!(mcu.cpu.r[20], 0x08);

    // Closing the switch on a pin that drives high is a short circuit,
    // which stops the run.
    mcu.drive(switch3, Drive::Low);
    assert_eq!(mcu.nets().level(pd3), Level::Conflict);
    let time = mcu.sim.now();
    let components = vec![
        Component { reference: "U1".into(), value: Some("ATmega328P".into()) },
        Component { reference: "bench".into(), value: None },
    ];
    assert_eq!(mcu.run(100), Err(Fault::ShortCircuit { net: "PD3".into(), time, components }));
}

/// Firmware reading a button that has no pull-up: while the button is
/// open the pin floats, which reads as noise on hardware. That stops the
/// run unless the test allows it. The other pins of port D float too, but
/// nothing is connected to them.
#[test]
fn reading_a_floating_button_is_a_finding() {
    let program = avr_asm!(
        "
            nop
            in r20, PIND
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf(program);
    let pd2 = mcu.pin("PD2").unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    mcu.nets_mut().add_driver(pd2, bench, Electrical::PLACEHOLDER); // the open button
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
        mcu.run(100)
    else {
        panic!("no finding")
    };
    assert_eq!(
        (kind, net.as_deref(), by),
        (FindingKind::FloatingInput, Some("PD2"), "a PINx register")
    );

    let mut mcu = load_elf(program);
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    mcu.nets_mut().add_driver(pd2, bench, Electrical::PLACEHOLDER);
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.sim.findings().len(), 1);
    assert_eq!(mcu.sim.findings()[0].net, Some(pd2));
}

/// With RSTDISBL programmed, PC6 is an I/O pin (DS40002061B section 14.3.2).
#[test]
fn port_c_has_seven_pins_with_rstdisbl_programmed() {
    let config = crystal(16_000_000).program("RSTDISBL");
    let mut mcu = load_elf_for(
        config,
        avr_asm!(
            "
            ldi r16, 0xFF
            out DDRC, r16
            out PORTC, r16
            nop
            in r20, PINC
            in r21, DDRC
            in r22, PORTC
        done:
            rjmp done
        "
        ),
    );
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]], [0x7F; 3]);
}

/// A program that sets every bit of a port's DDRx and PORTx, and reads its
/// PINx, DDRx and PORTx, from `pinx` on.
fn set_port(pinx: u16) -> impl FnOnce(&mut Asm) {
    move |a| {
        a.ldi(16, 0xFF).out(pinx + 1, 16).out(pinx + 2, 16).nop();
        a.input(20, pinx).input(21, pinx + 1).input(22, pinx + 2).halt();
    }
}

/// What [`set_port`] reads on `board`.
fn port_reads(board: Board, pinx: u16) -> [u8; 3] {
    let mut mcu = build_for(board, set_port(pinx));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    [mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]]
}

/// DS40002061B section 14.3.1: "If PB7 is used as a clock pin, DDB7, PORTB7
/// and PINB7 will all read 0", and PB6 likewise. A crystal uses both, an
/// external clock, on XTAL1, only PB6 (table 9-1 and figure 9-4), and the
/// internal RC oscillator neither.
#[test]
fn port_b_has_the_pins_that_carry_no_clock() {
    const PINB: u16 = 0x03;
    let on = |cksel| Board::new(atmega328p::device()).fuse("CKSEL", cksel).skip_start_up();
    assert_eq!(port_reads(on(0b1111).crystal(16_000_000), PINB), [0x3F; 3]);
    assert_eq!(port_reads(on(0b0100).crystal(32_768), PINB), [0x3F; 3]);
    assert_eq!(port_reads(on(0b0000).external_clock(16_000_000), PINB), [0xBF; 3]);
    assert_eq!(port_reads(on(0b0010), PINB), [0xFF; 3]);
}

/// Atmel-7799E section 2.2.14: PC0 is XTAL2 on the ATmega16U2, and XTAL1 a pin
/// of its own. Port C has PC2 and PC4 to PC7 too, and PC1 is RESET here.
#[test]
fn port_c_of_the_atmega16u2_has_pc0_unless_it_carries_xtal2() {
    const PINC: u16 = 0x06;
    let on = |cksel| Board::new(atmega16u2::device()).fuse("CKSEL", cksel).skip_start_up();
    assert_eq!(port_reads(on(0b1111).crystal(16_000_000), PINC), [0xF4; 3]);
    assert_eq!(port_reads(on(0b0010), PINC), [0xF5; 3]);
}

/// No logic level is on the pins of a crystal, so PCINT6, which DS40002061B
/// table 14-3 has on XTAL1's, has nothing to detect a change with.
#[test]
fn a_pin_change_interrupt_on_a_pin_of_the_crystal_is_a_fault() {
    let mut mcu = build_for(crystal(16_000_000), |a| {
        a.ldi(16, 1 << 6).sts(exint::PCMSK0, 16);
        a.ldi(16, 1).sts(exint::PCICR, 16).nop().nop().halt();
    });
    let fault = mcu.run(100).unwrap_err().to_string();
    let what = "read PB6 at 375 ns, whose voltage depends on Y1: that is not modelled yet";
    assert!(fault.ends_with(what), "{fault}");
}

/// A board that wires the crystal's nets to the chip has it before the chip.
#[test]
fn a_chip_runs_from_a_crystal_that_was_on_the_board_first() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let ends = ["X1", "X2"].map(|name| sim.add_net(name));
    let pins = Pins { input: ends[1], output: ends[0], ground: rails.gnd };
    let mut y1 = sim.build_component("Y1", None);
    let crystal_16mhz = Crystal::new(Frequency::from_mhz(16));
    add_crystal(&mut y1, pins, crystal_16mhz, Capacitance::from_pf(22));
    let id = Mcu::builder("U1", crystal(16_000_000).config)
        .connect("PB7", ends[0])
        .connect("PB6", ends[1])
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    sim.get_mut(id).load(&[Segment { addr: 0, data: vec![0; 64] }]).unwrap();
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(sim.get(id).chip.clock().hz(), 16_000_000);
}

/// A part that drives a pin of the crystal stops the chip from starting, and is
/// named.
#[test]
fn a_chip_does_not_start_with_a_driver_on_its_crystal() {
    let mut mcu = crystal(16_000_000).build().unwrap();
    let xtal1 = mcu.pin("PB6").unwrap();
    let rails = mcu.rails;
    let mut bench = mcu.sim.build_component("U2", None).on(rails);
    let driver = bench.add_driver(xtal1, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    assert_eq!(
        mcu.start().unwrap_err().to_string(),
        "U1 (ATmega328P): SYSTEM: U2 on the board, a driver on a net of a crystal's circuit, is \
         not modelled yet"
    );
}

/// Changing PUD or IVSEL is a fault, as the model treats them as fixed.
///
/// DS40002061B section 14.2.1: PUD "disables the pull-up function for all
/// pins in all ports when set". Section 12.5.1: IVSEL moves the interrupt
/// vectors to the boot section.
#[test]
fn settings_the_model_treats_as_fixed_are_faults_when_changed() {
    for (program, what) in [
        (
            avr_asm!(
                "
                    ldi r16, 1 << PUD
                    sts MCUCR + 0x20, r16
                "
            ),
            "the global pull-up disable (PUD)",
        ),
        (
            avr_asm!(
                "
                    ldi r16, 1 << IVSEL
                    sts MCUCR + 0x20, r16
                "
            ),
            "moving the interrupt vectors (IVSEL)",
        ),
    ] {
        let mut mcu = load_elf(program);
        let fault = PeripheralFault::Unmodelled { what };
        assert_eq!(mcu.run(100), Err(in_atmega328p(in_peripheral("SYSTEM", fault))));
    }
    // The values that leave things as they are go through.
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 1 << IVCE
            sts MCUCR + 0x20, r16   ; IVCE alone
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
}

// ---- the clock prescaler ----

const CLKPR: u16 = 0x61;
const PS_PER_CYCLE: u64 = 62_500;

/// The clock prescaler slows the CPU clock from the edge after the write.
///
/// DS40002061B section 9.11: "From the time the CLKPS values are written,
/// it takes between T1 + T2 and T1 + 2 * T2 before the new clock frequency
/// is active", and "the exact time ... cannot be exactly predicted". The
/// model takes the earliest, T1 + T2.
#[test]
fn the_clock_prescaler_slows_the_cpu_clock_from_the_edge_after_the_write() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 1 << CLKPCE    ; cycle 0
            sts CLKPR, r16          ; cycles 1 and 2: CLKPCE is set at edge 3
            ldi r16, 0x03           ; cycle 3
            sts CLKPR, r16          ; cycles 4 and 5: division by 8 written at edge 6
            ldi r17, 1 << PB5       ; cycle 6, the last at 16 MHz
            out DDRB, r17           ; cycle 7: PB5 becomes an output at edge 8
            out PORTB, r17          ; cycle 8: and goes high at edge 9
            lds r20, CLKPR
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.chip.clock().hz(), 2_000_000);
    assert_eq!(mcu.cpu.r[20], 0x03, "CLKPS reads back, CLKPCE has cleared");
    // Edges up to 7 are 62.5 ns apart, later ones 500 ns.
    let edge = |n: u64| Time::from_ps(7 * PS_PER_CYCLE + (n - 7) * 8 * PS_PER_CYCLE);
    assert_eq!(
        mcu.nets().history(mcu.pin("PB5").unwrap()),
        [(Time::ZERO, Level::Floating), (edge(8), Level::Low), (edge(9), Level::High)]
    );
    assert_eq!(mcu.now(), edge(mcu.cycles()));
}

/// DS40002061B figure 29-1: from 2.7 V, where 10 MHz is allowed, to 4.5 V and
/// 20 MHz the limit is linear, so 16 MHz needs 3.78 V. Section 9.11: "The
/// Application software must ensure that a sufficient division factor is
/// chosen if the selected clock source has a higher frequency than the maximum
/// frequency of the device at the present operating conditions."
#[test]
fn a_clock_beyond_the_speed_grade_at_the_supplys_voltage_is_a_finding() {
    let run = |config: Board, volts| {
        let mut mcu = build_for(config, |p| {
            p.ldi(16, 0x80).ldi(17, 0x00).sts(CLKPR, 16).sts(CLKPR, 17).halt();
        });
        mcu.set_volts(volts);
        let result = mcu.run(100);
        (result.err().map(|fault| fault.to_string()), mcu.now())
    };
    let too_fast = "U1 (ATmega328P): the clock (16 MHz, which needs VCC at 3.78 V) was faster \
                    than the supply allows on VCC at ";
    let undivided = || crystal(16_000_000);
    assert_eq!(run(undivided(), 3.78).0, None);
    let (fault, at) = run(undivided(), 3.3);
    assert!(fault.as_ref().is_some_and(|fault| fault.starts_with(too_fast)), "{fault:?}");
    assert_eq!(at, Time::ZERO);
    // Divided by 8 it is 2 MHz, until the firmware writes CLKPR.
    let divided = || undivided().program("CKDIV8");
    assert_eq!(run(divided(), 5.0).0, None);
    let (fault, at) = run(divided(), 3.3);
    assert!(fault.as_ref().is_some_and(|fault| fault.starts_with(too_fast)), "{fault:?}");
    assert_eq!(at, Time::from_ns(6 * 500), "the write is at edge 6");
}

/// CLKPS changes only within four cycles of setting CLKPCE.
///
/// DS40002061B section 9.12.2: "CLKPCE is cleared by hardware four cycles
/// after it is written or when CLKPS bits are written." Section 9.11: the
/// change needs CLKPCE first.
#[test]
fn the_clock_prescaler_only_changes_within_four_cycles_of_setting_clkpce() {
    let with_gap = |nops: usize| {
        let mut mcu = build(|p| {
            p.ldi(16, 0x80).ldi(17, 0x01); //   cycles 0 and 1
            p.sts(CLKPR, 16); //                CLKPCE is set at edge 4, for cycles 4 to 7
            for _ in 0..nops {
                p.nop();
            }
            p.lds(20, CLKPR); //                read in cycle 5 + nops
            p.sts(CLKPR, 17); //                written in cycle 7 + nops
            p.lds(21, CLKPR);
            p.halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        (mcu.cpu.r[20], mcu.cpu.r[21], mcu.chip.clock().hz())
    };
    // CLKPCE is set during cycles 4 to 7. A write in the last of them
    // still counts; one cycle later it is ignored.
    assert_eq!(with_gap(0), (0x80, 0x01, 8_000_000));
    assert_eq!(with_gap(1), (0x80, 0x00, 16_000_000), "read in cycle 6, written in cycle 8");
    assert_eq!(with_gap(3), (0x00, 0x00, 16_000_000), "read in cycle 8");

    // Without CLKPCE first, nothing happens at all.
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0x03
            sts CLKPR, r16
            ldi r16, (1 << CLKPCE) | 0x03
            sts CLKPR, r16
            lds r20, CLKPR
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.chip.clock().hz()), (0, 16_000_000));
}

/// A reserved CLKPS setting, or one that gives a clock that is not a whole
/// number of hertz, is a fault.
///
/// DS40002061B table 9-17: CLKPS above 1000 is reserved.
#[test]
fn clock_prescaler_settings_that_cannot_be_modelled_are_faults() {
    let set = |source_hz: u64, clkps: u8| {
        let mut mcu = build_for(crystal(source_hz), |p| {
            p.ldi(16, 0x80).ldi(17, clkps).sts(CLKPR, 16).sts(CLKPR, 17).halt();
        });
        mcu.run(100)
    };
    assert_eq!(set(16_000_000, 8), Ok(Stop::Halted));
    assert_eq!(
        set(16_000_000, 9),
        Err(in_atmega328p(in_peripheral(
            "SYSTEM",
            PeripheralFault::Unmodelled { what: "a reserved clock prescaler setting (CLKPS)" }
        )))
    );
    assert_eq!(
        set(1_000_000, 8),
        Err(in_atmega328p(in_peripheral(
            "SYSTEM",
            PeripheralFault::Unmodelled {
                what: "a prescaled clock that is not a whole number of hertz"
            }
        )))
    );
}

/// Timer0 overflows wake the CPU, and the handler toggles PB5. The timer is
/// started before the clock is divided by `2^clkps`, so its first wake-up
/// is already waiting when the frequency changes. Returns the times of the
/// toggles and the clock.
fn toggle_on_overflow(clkps: u8) -> (Vec<Time>, Clock) {
    let elf = avr_asm!(
        "
            jmp main
            .org 4 * TIMER0_OVF_vect_num, 0xff
            jmp overflow
            .org _VECTORS_SIZE, 0xff
        overflow:
            sbi PINB, PINB5         ; toggle PB5
            reti
        main:
            ldi r16, 1 << DDB5      ; cycles 3 and 4, after the 3 of the reset jump
            out DDRB, r16
            ldi r16, 1              ; cycles 5 and 6
            out TCCR0B, r16
            sts TIMSK0, r16         ; cycles 7 and 8
            out SMCR, r16           ; cycle 9
            ldi r16, 1 << CLKPCE    ; cycles 10 and 11
        clkps:
            ldi r17, 0              ; patched below
            sts CLKPR, r16          ; cycles 12 and 13
            sts CLKPR, r17          ; cycles 14 and 15: written at edge 16
            sei
        1:  sleep
            rjmp 1b
        "
    );
    let mut mcu = load_elf(elf);
    // ldi r17, clkps
    let ldi = u32::from(label(elf, "clkps"));
    assert_eq!(mcu.mem.flash_word(ldi), Some(0xE010));
    mcu.mem.load_flash(ldi * 2, &[0x10 | clkps]).unwrap();

    assert_eq!(mcu.run_until(Time::from_ms(2)), Ok(Stop::Deadline));
    let nets = mcu.nets();
    let toggles =
        nets.history(mcu.pin("PB5").unwrap())[2..].iter().map(|&(time, _)| time).collect();
    (toggles, mcu.chip.clock().clone())
}

/// A timer that is already waiting follows a change of the clock.
///
/// DS40002061B section 9.11: the prescaler divides "the clock frequency of
/// the CPU and all synchronous peripherals".
#[test]
fn a_timer_that_is_already_waiting_follows_a_change_of_the_clock() {
    let (fast, fast_clock) = toggle_on_overflow(0);
    let (slow, slow_clock) = toggle_on_overflow(3);
    assert!(fast.len() > 100 && slow.len() > 10, "{} and {} toggles", fast.len(), slow.len());

    // The same things happen at the same clock edges...
    let edges = |times: &[Time], clock: &Clock| -> Vec<u64> {
        times.iter().map(|&time| clock.edge_at_or_after(time)).collect()
    };
    assert_eq!(edges(&slow, &slow_clock), edges(&fast, &fast_clock)[..slow.len()]);
    // ...but from edge 17 on, the edges of the divided clock are 500 ns
    // apart instead of 62.5 ns.
    let mut expected = Clock::new(16_000_000);
    expected.set_frequency(17, 2_000_000);
    for (index, &time) in slow.iter().enumerate() {
        let edge = fast_clock.edge_at_or_after(fast[index]);
        assert!(edge > 17);
        assert_eq!(time, expected.time_of_edge(edge), "toggle {index}");
        if index > 0 {
            assert_eq!(time - slow[index - 1], Time::from_us(128), "256 cycles of 500 ns");
        }
    }
}

/// Loading firmware resets the core, as at power-on, on the AVR as on the
/// Cortex-M0+.
#[test]
fn loading_firmware_resets_the_core() {
    let mut mcu = mcu_with(&[0x0000, 0x0000]); // NOP; NOP
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.pc, 1);
    mcu.load(&[Segment { addr: 0, data: vec![0; 4] }]).unwrap();
    assert_eq!(mcu.cpu.pc, 0);
}

// ---- chips on a board ----

/// A chip added to a board that has already run starts then: its first
/// cycle is at the time it is added, and what it drives comes after.
#[test]
fn a_chip_added_later_starts_then() {
    use microsim_core::sim::net::{Drive, Level};
    use microsim_core::sim::{Sim, Time};

    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let wire = sim.nets_mut().add("wire");
    let other =
        sim.build_component("bench", None).on(rails).add_driver(wire, Electrical::PLACEHOLDER);
    sim.schedule_drive(other, Drive::High, Time::from_us(1));
    sim.schedule_drive(other, Drive::HighZ, Time::from_us(2));
    sim.run_to(Time::from_us(3)).unwrap();

    let id = Mcu::builder("U1", crystal(16_000_000).config)
        .connect("PD5", wire)
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    let elf = avr_asm!(
        "
        sbi DDRD, DDD5
    done:
        rjmp done
    "
    );
    sim.get_mut(id).mem.load_flash(0, &elf_flash(elf)).unwrap();
    place_crystal(&mut sim, id, atmega328p::device(), 16_000_000);
    assert_eq!(sim.get(id).cycles(), 0);
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Halted));
    // SBI takes two cycles and its write takes effect at the edge that
    // ends it: 125 ns at 16 MHz.
    assert_eq!(
        sim.nets().history(wire)[2..],
        [(Time::from_us(2), Level::Floating), (Time::from_ns(3_125), Level::Low)]
    );
}

/// Two chips whose pins are on one net of the board, as a board's wiring
/// connects them: one drives PD5 high, the other reads it on its PC0.
#[test]
fn chips_on_a_board_share_the_nets_it_gives_their_pins() {
    use microsim_core::sim::{Sim, Time};

    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let wire = sim.nets_mut().add("wire");
    let driver = Mcu::builder("U1", crystal(16_000_000).config)
        .connect("PD5", wire)
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    let reader = Mcu::builder("U2", crystal(16_000_000).config)
        .connect("PC0", wire)
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    let mut load = |id: microsim_core::sim::Id<Mcu>, elf: &[u8]| {
        place_crystal(&mut sim, id, atmega328p::device(), 16_000_000);
        sim.get_mut(id).mem.load_flash(0, &elf_flash(elf)).unwrap();
    };
    load(
        driver,
        avr_asm!(
            "
            sbi DDRD, DDD5
            sbi PORTD, PORTD5
        done:
            rjmp done
        "
        ),
    );
    load(
        reader,
        avr_asm!(
            "
            .rept 10
            nop
            .endr
            in r20, PINC
        done:
            rjmp done
        "
        ),
    );

    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Halted));
    assert_eq!(sim.get(driver).pin("PD5"), Ok(wire));
    assert_eq!(sim.get(reader).pin("PC0"), Ok(wire));
    assert_eq!(sim.get(reader).cpu.r[20] & 1, 1, "the reader sees the driver's pin");
}

/// DS40002061B figure 1-1: the 32 TQFP has GND on pins 3, 5 and 21, VCC on 4
/// and 6 and AVCC on 18. A chip without power does nothing, so it is not
/// built with one of them on no net. AREF, pin 20, may be left open.
#[test]
fn a_chip_with_a_supply_pin_on_no_net_is_not_built() {
    use microsim_core::sim::Sim;

    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let supplied = || {
        let chip = Mcu::builder("U1", crystal(16_000_000).config);
        let chip = chip.supply("4", rails.vcc).supply("6", rails.vcc).supply("18", rails.vcc);
        chip.supply("3", rails.gnd).supply("5", rails.gnd)
    };
    let error = supplied().build(&mut sim).err();
    let why = "its pin 21, GND, is not connected".to_owned();
    assert_eq!(error, Some(BuildError::Power { reference: "U1".into(), why }));

    let id = supplied().rails(rails).build(&mut sim).expect("the chip has power");
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    assert_eq!(sim.get(id).supply("21"), Some(rails.gnd));
    assert_eq!(sim.get(id).supply("20"), None, "AREF");
}

/// A board can only wire the pins the chip has. Port C has no PC7.
#[test]
fn a_board_cannot_wire_a_pin_the_chip_lacks() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let wire = sim.nets_mut().add("wire");
    let Err(BuildError::NoSuchPin(error)) = Mcu::builder("U1", crystal(16_000_000).config)
        .connect("PC7", wire)
        .rails(rails)
        .build(&mut sim)
    else {
        panic!("the chip was built");
    };
    assert_eq!((&error.chip[..], &error.pin[..]), ("ATmega328P", "PC7"));
    assert!(error.pins.iter().any(|pin| pin == "PC6"));
    assert!(error.to_string().starts_with("the ATmega328P has no pin PC7. Its pins are PB0, "));
}

// ---- images: one program for many chips ----

/// Chips loaded from one image keep one copy of its flash between them,
/// and each runs the program.
#[test]
fn chips_loaded_from_one_image_share_its_flash() {
    use super::atmega328p::device;
    use super::mega::{Image, Mega};

    let program = parse_elf(
        avr_asm!(
            "
            ldi r16, 0x2A
        done:
            rjmp done
        "
        ),
        EM_AVR,
    )
    .unwrap();
    let image = Image::new(device(), &program).unwrap();
    let mut chips: Vec<Standalone> = (0..3).map(|_| crystal(16_000_000).build().unwrap()).collect();
    for chip in &mut chips {
        chip.load_image(&image).unwrap();
        assert!(chip.mem.shares_flash_with(&image));
        run_to_halt(chip);
        assert_eq!(chip.cpu.r[16], 0x2A);
    }
}

/// A chip that writes to its flash gets a copy of its own first: the
/// image, and the other chips loaded from it, keep the program.
#[test]
fn a_chip_that_writes_its_flash_stops_sharing_it() {
    use super::atmega328p::device;
    use super::mega::{Image, Mega};

    let program = parse_elf(
        avr_asm!(
            "
            ldi r16, 0x2A
        done:
            rjmp done
        "
        ),
        EM_AVR,
    )
    .unwrap();
    let image = Image::new(device(), &program).unwrap();
    let mut changed = crystal(16_000_000).build().unwrap();
    let mut other = crystal(16_000_000).build().unwrap();
    changed.load_image(&image).unwrap();
    other.load_image(&image).unwrap();
    changed.mem.load_flash(0, &elf_flash(avr_asm!("ldi r16, 0x2B"))).unwrap();

    assert!(!changed.mem.shares_flash_with(&image));
    assert!(other.mem.shares_flash_with(&image));
    run_to_halt(&mut changed);
    run_to_halt(&mut other);
    assert_eq!((changed.cpu.r[16], other.cpu.r[16]), (0x2B, 0x2A));
}

/// An image is the whole of flash: what it leaves out is erased, whatever
/// the chip held before. Its EEPROM segments go into the EEPROM, and the
/// rest of the EEPROM keeps what it had.
#[test]
fn an_image_replaces_flash_and_fills_in_the_eeprom() {
    use super::atmega328p::device;
    use super::eeprom::ELF_ADDRESS;
    use super::mega::{Image, Mega};

    let mut program = parse_elf(avr_asm!("done: rjmp done"), EM_AVR).unwrap();
    program.push(Segment { addr: ELF_ADDRESS + 2, data: vec![0x12, 0x34] });
    let image = Image::new(device(), &program).unwrap();
    let mut mcu = mcu_with(&[0; 8]);
    mcu.eeprom_mut().contents_mut()[0] = 0x77;
    mcu.load_image(&image).unwrap();

    assert_eq!(mcu.mem.flash_word(4), Some(0xFFFF), "erased");
    assert_eq!(mcu.eeprom().contents()[..4], [0x77, 0xFF, 0x12, 0x34]);
}

#[test]
#[should_panic(expected = "an image for the ATmega168P cannot be loaded into the ATmega328P")]
fn an_image_is_for_one_device() {
    use super::mega::{Image, Mega};

    let image = Image::new(super::atmega168p::device(), &[]).unwrap();
    crystal(16_000_000).build().unwrap().load_image(&image).unwrap();
}

// ---- chips that share a net ----

/// Two chips with PD5 on one net that the board pulls up, running the
/// programs `first` and `second`, until both have halted. The net's history.
fn share_a_net(hz: [u64; 2], first: &[u8], second: &[u8]) -> Vec<(Time, Level)> {
    use microsim_core::sim::net::Drive;
    use microsim_core::sim::{Sim, Time};

    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let wire = sim.add_net("wire");
    let pull_up =
        sim.build_component("bench", None).on(rails).add_driver(wire, Electrical::PLACEHOLDER);
    sim.drive(pull_up, Drive::PullUp);
    for (reference, hz, program) in [("U1", hz[0], first), ("U2", hz[1], second)] {
        let id = Mcu::builder(reference, crystal(hz).config)
            .connect("PD5", wire)
            .rails(rails)
            .build(&mut sim)
            .unwrap();
        place_crystal(&mut sim, id, atmega328p::device(), hz);
        sim.get_mut(id).mem.load_flash(0, &elf_flash(program)).unwrap();
    }
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Halted));
    sim.nets().history(wire).to_vec()
}

/// Two chips on the same clock change one net in the order of their
/// writes, not in the order the simulation executes their instructions.
/// Both start an instruction at cycle 2: the first chip an SBI, the second
/// an OUT that lets the net go. The OUT ends a cycle before the SBI, so
/// the net is high for that cycle. DS40002061B section 37, instruction
/// set summary: SBI takes 2 clocks, OUT, LDI and NOP take 1. A write
/// takes effect at the edge that ends its instruction.
#[test]
fn chips_on_one_clock_change_a_shared_net_in_time_order() {
    use microsim_core::sim::Time;
    use microsim_core::sim::net::Level;

    let history = share_a_net(
        [16_000_000; 2],
        avr_asm!(
            "
            nop
            nop
            sbi DDRD, DDD5          ; low from edge 4
        done:
            rjmp done
        "
        ),
        avr_asm!(
            "
            ldi r16, 1 << DDD5
            out DDRD, r16           ; low from edge 2
            out DDRD, r1            ; r1 is 0: released from edge 3
        done:
            rjmp done
        "
        ),
    );
    let edge = |n: u64| Time::from_ps(n * 62_500);
    assert_eq!(
        history,
        [
            (Time::ZERO, Level::High),
            (edge(2), Level::Low),
            (edge(3), Level::High),
            (edge(4), Level::Low),
        ]
    );
}

/// The same with a slow chip and a fast one. The slow chip's first
/// instruction ends after the fast chip has run its whole program.
/// DS40002061B section 37, as above.
#[test]
fn chips_on_different_clocks_change_a_shared_net_in_time_order() {
    use microsim_core::sim::Time;
    use microsim_core::sim::net::Level;

    let history = share_a_net(
        [1_000_000, 16_000_000],
        avr_asm!(
            "
            sbi DDRD, DDD5          ; low from its edge 2, at 2 us
        done:
            rjmp done
        "
        ),
        avr_asm!(
            "
            ldi r16, 1 << DDD5
            out DDRD, r16           ; low from its edge 2, at 125 ns
            out DDRD, r1            ; released from its edge 3
        done:
            rjmp done
        "
        ),
    );
    assert_eq!(
        history,
        [
            (Time::ZERO, Level::High),
            (Time::from_ps(125_000), Level::Low),
            (Time::from_ps(187_500), Level::High),
            (Time::from_us(2), Level::Low),
        ]
    );
}

/// A reset sets the I/O registers to their initial values and starts the
/// program from the reset vector (DS40002061B section 11.1). It says nothing of
/// r0 to r31. Microchip's simulator core keeps them through every reset, and so
/// does this model. Hardware has not been asked yet.
#[test]
fn a_reset_keeps_r0_to_r31() {
    for cause in [Reset::External, Reset::PowerOn] {
        let mut mcu = load_elf(avr_asm!(
            "
                ldi r16, 0xA5
                ldi r31, 0x5A
                mov r0, r16
            1:  rjmp 1b
            "
        ));
        run_to_halt(&mut mcu);
        assert_eq!(mcu.reset(cause), Ok(()));
        assert_eq!((mcu.cpu.pc, mcu.cpu.r[0], mcu.cpu.r[16], mcu.cpu.r[31]), (0, 0xA5, 0xA5, 0x5A));
    }
}
