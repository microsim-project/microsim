//! Tests of the AVR core on the ATmega328P memory map.
//!
//! Flag tests compare the core, which uses the bitwise formulas from the
//! datasheet, against a reference written with plain wide arithmetic.

use super::Fault;
use super::asm::Asm;
use super::atmega328p::{Mcu, RAM_END, Standalone, Stop};
use super::cpu::flag::{C, H, I, N, S, T, V, Z};
use super::timer0::Timer0;
use microsim_asm::avr_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Clock;
use microsim_loader::{EM_AVR, Segment, parse_elf};

fn mcu_with(words: &[u16]) -> Standalone {
    let mut mcu = Standalone::new(16_000_000);
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    mcu.mem.load_flash(0, &bytes).unwrap();
    mcu
}

/// A chip with the program of an ELF file in its flash.
fn load_elf(elf: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(16_000_000);
    mcu.load(&parse_elf(elf, EM_AVR).unwrap()).unwrap();
    mcu
}

fn build(program: impl FnOnce(&mut Asm)) -> Standalone {
    let mut asm = Asm::new();
    program(&mut asm);
    mcu_with(&asm.words)
}

/// Run to the halt instruction and return the cycles used, including the
/// two cycles of the halting jump itself.
fn run_to_halt(mcu: &mut Standalone) -> u64 {
    assert_eq!(mcu.run(100_000_000), Ok(Stop::Halted));
    mcu.cycles()
}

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

#[test]
fn add_and_adc_flags_match_arithmetic_for_all_inputs() {
    for with_carry in [false, true] {
        let mut mcu = build(|p| {
            if with_carry {
                p.adc(16, 17)
            } else {
                p.add(16, 17)
            };
        });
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

#[test]
fn subtract_and_compare_flags_match_arithmetic_for_all_inputs() {
    // (instruction, uses carry and chains Z, stores the result)
    type Emit = fn(&mut Asm, u16, u16) -> &mut Asm;
    let cases: [(Emit, bool, bool); 4] = [
        (Asm::sub, false, true),
        (Asm::sbc, true, true),
        (Asm::cp, false, false),
        (Asm::cpc, true, false),
    ];

    for (emit, with_carry, stores) in cases {
        let mut mcu = build(|p| {
            emit(p, 16, 17);
        });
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
        let mut reg = build(|p| {
            p.sub(16, 17);
        });
        let mut reg_carry = build(|p| {
            p.sbc(16, 17);
        });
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

#[test]
fn neg_is_subtraction_from_zero() {
    let mut neg = build(|p| {
        p.neg(17);
    });
    let mut sub = build(|p| {
        p.sub(16, 17);
    });
    for a in 0..=255u8 {
        neg.cpu.pc = 0;
        neg.cpu.r[17] = a;
        neg.cpu.sreg = 0;
        neg.step().unwrap();
        let (result, flags) = exec_two_reg(&mut sub, 0, a, 0);
        assert_eq!((neg.cpu.r[17], neg.cpu.sreg), (result, flags), "a={a:#x}");
    }
}

#[test]
fn inc_and_dec_leave_carry_and_flag_signed_overflow() {
    for (is_inc, carry) in [(true, 0), (true, C), (false, 0), (false, C)] {
        let mut mcu = build(|p| {
            if is_inc {
                p.inc(16)
            } else {
                p.dec(16)
            };
        });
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

#[test]
fn logic_and_shift_flags() {
    // (program, r16, r17, sreg before) -> (r16, sreg after)
    let run = |emit: fn(&mut Asm), a: u8, b: u8, sreg: u8| {
        let mut mcu = build(emit);
        exec_two_reg(&mut mcu, a, b, sreg)
    };
    // Logic clears V and leaves C and H alone.
    assert_eq!(
        run(
            |p| {
                p.and(16, 17);
            },
            0xF0,
            0x0F,
            C | V | H
        ),
        (0x00, C | H | Z)
    );
    assert_eq!(
        run(
            |p| {
                p.or(16, 17);
            },
            0x80,
            0x01,
            V
        ),
        (0x81, N | S)
    );
    assert_eq!(
        run(
            |p| {
                p.eor(16, 17);
            },
            0xFF,
            0xFF,
            0
        ),
        (0x00, Z)
    );
    assert_eq!(
        run(
            |p| {
                p.andi(16, 0x0F);
            },
            0x3C,
            0,
            0
        ),
        (0x0C, 0)
    );
    assert_eq!(
        run(
            |p| {
                p.ori(16, 0x80);
            },
            0x01,
            0,
            0
        ),
        (0x81, N | S)
    );
    // COM always sets carry.
    assert_eq!(
        run(
            |p| {
                p.com(16);
            },
            0xFF,
            0,
            0
        ),
        (0x00, C | Z)
    );
    assert_eq!(
        run(
            |p| {
                p.com(16);
            },
            0x0F,
            0,
            0
        ),
        (0xF0, C | N | S)
    );
    // Shifts: C is the bit shifted out, V = N xor C, S = N xor V.
    assert_eq!(
        run(
            |p| {
                p.lsr(16);
            },
            0x01,
            0,
            0
        ),
        (0x00, C | Z | V | S)
    );
    assert_eq!(
        run(
            |p| {
                p.lsr(16);
            },
            0x80,
            0,
            C
        ),
        (0x40, 0)
    );
    assert_eq!(
        run(
            |p| {
                p.asr(16);
            },
            0x81,
            0,
            0
        ),
        (0xC0, C | N | S)
    );
    assert_eq!(
        run(
            |p| {
                p.asr(16);
            },
            0x80,
            0,
            0
        ),
        (0xC0, N | V)
    );
    assert_eq!(
        run(
            |p| {
                p.ror(16);
            },
            0x01,
            0,
            C
        ),
        (0x80, C | N | S)
    );
    assert_eq!(
        run(
            |p| {
                p.ror(16);
            },
            0x02,
            0,
            0
        ),
        (0x01, 0)
    );
    // SWAP, BST and BLD.
    assert_eq!(
        run(
            |p| {
                p.swap(16);
            },
            0xA5,
            0,
            0
        ),
        (0x5A, 0)
    );
    assert_eq!(
        run(
            |p| {
                p.bst(17, 3);
            },
            0,
            0x08,
            0
        ),
        (0, T)
    );
    assert_eq!(
        run(
            |p| {
                p.bst(17, 3);
            },
            0,
            0xF7,
            T
        ),
        (0, 0)
    );
    assert_eq!(
        run(
            |p| {
                p.bld(16, 6);
            },
            0x00,
            0,
            T
        ),
        (0x40, T)
    );
    assert_eq!(
        run(
            |p| {
                p.bld(16, 6);
            },
            0xFF,
            0,
            0
        ),
        (0xBF, 0)
    );
}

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

#[test]
fn multiply_family() {
    // (emit, r16, r17) -> (r1:r0, sreg)
    let run = |emit: fn(&mut Asm), a: u8, b: u8| {
        let mut mcu = build(emit);
        exec_two_reg(&mut mcu, a, b, H | N);
        assert_eq!(mcu.cycles(), 2);
        (mcu.cpu.reg16(0), mcu.cpu.sreg & !(H | N))
    };
    assert_eq!(
        run(
            |p| {
                p.mul(16, 17);
            },
            0xFF,
            0xFF
        ),
        (0xFE01, C)
    );
    assert_eq!(
        run(
            |p| {
                p.mul(16, 17);
            },
            0x00,
            0xFF
        ),
        (0x0000, Z)
    );
    assert_eq!(
        run(
            |p| {
                p.mul(16, 17);
            },
            12,
            12
        ),
        (144, 0)
    );
    assert_eq!(
        run(
            |p| {
                p.muls(16, 17);
            },
            0xFF,
            0xFF
        ),
        (0x0001, 0)
    ); // -1 * -1
    assert_eq!(
        run(
            |p| {
                p.muls(16, 17);
            },
            0x80,
            0x7F
        ),
        (0xC080, C)
    ); // -128 * 127
    assert_eq!(
        run(
            |p| {
                p.mulsu(16, 17);
            },
            0xFF,
            0xFF
        ),
        (0xFF01, C)
    ); // -1 * 255
    assert_eq!(
        run(
            |p| {
                p.mulsu(16, 17);
            },
            0x02,
            0xFF
        ),
        (0x01FE, 0)
    );
    // Fractional multiplies shift left once; C is the bit shifted out.
    assert_eq!(
        run(
            |p| {
                p.fmul(16, 17);
            },
            0x80,
            0x80
        ),
        (0x8000, 0)
    ); // 1.0 * 1.0
    assert_eq!(
        run(
            |p| {
                p.fmul(16, 17);
            },
            0xFF,
            0xFF
        ),
        (0xFC02, C)
    );
    assert_eq!(
        run(
            |p| {
                p.fmuls(16, 17);
            },
            0x80,
            0x80
        ),
        (0x8000, 0)
    ); // -1.0 * -1.0 overflows
    assert_eq!(
        run(
            |p| {
                p.fmuls(16, 17);
            },
            0xC0,
            0x40
        ),
        (0xE000, C)
    ); // -0.5 * 0.5
    assert_eq!(
        run(
            |p| {
                p.fmulsu(16, 17);
            },
            0xC0,
            0x80
        ),
        (0xC000, C)
    ); // -0.5 * 1.0
}

// ---- programs ----

#[test]
fn sums_one_to_hundred_into_ram() {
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

/// The delay loop avr-libc generates for `_delay_ms(1000)` at 16 MHz, as
/// avr-gcc's listing has it. It must take exactly 16 000 000 cycles.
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

#[test]
fn calls_push_the_return_address_and_cost_the_documented_cycles() {
    let mut mcu = build(|p| {
        p.call(8); // 0: 4 cycles
        p.rcall(8); // 2: 3 cycles
        p.ldi(30, 8).ldi(31, 0); // 3, 4
        p.icall(); // 5: 3 cycles
        p.halt(); // 6
        p.nop(); // 7
        p.inc(20).ret(); // 8: subroutine, 1 + 4 cycles
    });
    mcu.step().unwrap();
    assert_eq!((mcu.cpu.pc, mcu.cycles(), mcu.cpu.sp), (8, 4, RAM_END - 2));
    // Return address 0x0002: low byte pushed first, so it sits at the top.
    assert_eq!(mcu.mem.peek(RAM_END), Some(0x02));
    assert_eq!(mcu.mem.peek(RAM_END - 1), Some(0x00));

    let cycles = run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 3);
    assert_eq!(mcu.cpu.sp, RAM_END);
    assert_eq!(cycles, (4 + 5) + (3 + 5) + 2 + (3 + 5) + 2);
}

/// A CALL and a RET whose stack is in the general purpose I/O registers
/// reach the chip twice each, and still push and pop the return address in
/// the documented cycles. DS40002061B section 7.5 has the stack in SRAM,
/// so firmware should never do this, but the core must not get it wrong.
#[test]
fn a_call_and_a_return_reach_a_stack_in_io_registers_byte_by_byte() {
    let mut mcu = build(|p| {
        p.ldi(16, 0x4B).out(0x3D, 16).ldi(16, 0).out(0x3E, 16); // 0..3: SP at GPIOR2
        p.ldi(16, 0xFF).out(0x2A, 16); // 4, 5: GPIOR1
        p.call(9); // 6: 4 cycles
        p.halt(); // 8
        p.input(17, 0x2A).input(18, 0x2B).ret(); // 9..11: 1 + 1 + 4 cycles
    });
    let cycles = run_to_halt(&mut mcu);
    // Return address 0x0008: low byte pushed first, to GPIOR2.
    assert_eq!((mcu.cpu.r[17], mcu.cpu.r[18]), (0x00, 0x08));
    assert_eq!((mcu.cpu.pc, mcu.cpu.sp), (8, 0x4B));
    assert_eq!(cycles, 6 + 4 + 6 + 2);
}

#[test]
fn jumps_and_reti() {
    let mut mcu = build(|p| {
        p.jmp(4); // 0: 3 cycles
        p.halt(); // 2
        p.nop(); // 3
        p.ldi(30, 9).ldi(31, 0).ijmp(); // 4..6: 1 + 1 + 2
        p.nop().nop(); // 7, 8
        p.ldi(16, 2).push(16).ldi(16, 0).push(16); // 9..12: return address 2, low byte first
        p.reti(); // 13: 4 cycles
    });
    let cycles = run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.pc, 2);
    assert!(mcu.cpu.flag(I), "RETI sets the interrupt flag");
    assert_eq!(cycles, 3 + 4 + (1 + 2 + 1 + 2) + 4 + 2);
}

#[test]
fn skips_cost_one_extra_cycle_per_skipped_word() {
    let cycles_of = |emit: fn(&mut Asm)| {
        let mut mcu = build(emit);
        mcu.cpu.r[17] = 0x01;
        mcu.step().unwrap();
        (mcu.cpu.pc, mcu.cycles())
    };
    // Not skipped.
    assert_eq!(
        cycles_of(|p| {
            p.sbrc(17, 0).nop();
        }),
        (1, 1)
    );
    // Skipping a one-word instruction.
    assert_eq!(
        cycles_of(|p| {
            p.sbrs(17, 0).nop();
        }),
        (2, 2)
    );
    assert_eq!(
        cycles_of(|p| {
            p.cpse(16, 16).nop();
        }),
        (2, 2)
    );
    // Skipping a two-word instruction.
    assert_eq!(
        cycles_of(|p| {
            p.sbrs(17, 0).call(0);
        }),
        (3, 3)
    );
    assert_eq!(
        cycles_of(|p| {
            p.sbrc(17, 1).jmp(0);
        }),
        (3, 3)
    );
    assert_eq!(
        cycles_of(|p| {
            p.sbrs(17, 0).lds(0, 0x100);
        }),
        (3, 3)
    );
    assert_eq!(
        cycles_of(|p| {
            p.sbrs(17, 0).sts(0x100, 0);
        }),
        (3, 3)
    );
    assert_eq!(
        cycles_of(|p| {
            p.cpse(16, 17).nop();
        }),
        (1, 1)
    );
}

#[test]
fn branches_take_two_cycles_when_taken() {
    let run = |emit: fn(&mut Asm), sreg: u8| {
        let mut mcu = build(emit);
        mcu.cpu.sreg = sreg;
        mcu.step().unwrap();
        (mcu.cpu.pc, mcu.cycles())
    };
    assert_eq!(
        run(
            |p| {
                p.breq(10);
            },
            Z
        ),
        (10, 2)
    );
    assert_eq!(
        run(
            |p| {
                p.breq(10);
            },
            0
        ),
        (1, 1)
    );
    assert_eq!(
        run(
            |p| {
                p.brne(10);
            },
            0
        ),
        (10, 2)
    );
    assert_eq!(
        run(
            |p| {
                p.brbs(0, 64);
            },
            C
        ),
        (64, 2)
    ); // furthest forward
    assert_eq!(
        run(
            |p| {
                p.rjmp(2047 + 1);
            },
            0
        ),
        (2048, 2)
    );
    // Backward jumps wrap around the end of flash.
    let mut mcu = build(|p| {
        p.word(0xCFFE); // rjmp .-4
    });
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.pc, 0x3FFF);
}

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

#[test]
fn movw_copies_register_pairs() {
    let mut mcu = build(|p| {
        p.ldi(28, 0x34).ldi(29, 0x12).movw(24, 28).movw(0, 24).mov(5, 29).halt();
    });
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.reg16(24), 0x1234);
    assert_eq!(mcu.cpu.reg16(0), 0x1234);
    assert_eq!(mcu.cpu.r[5], 0x12);
}

// ---- I/O and faults ----

/// When each kind of I/O instruction writes, seen on port B's pins: a
/// write takes effect at the edge that ends the cycle it happens in, and
/// two-cycle instructions write in their second cycle.
#[test]
fn io_writes_take_effect_at_the_end_of_their_cycle() {
    let mut mcu = build(|p| {
        p.ldi(16, 0xFF).out(DDRB_IO, 16); // write in cycle 1: outputs, low, at edge 2
        p.sbi(PORTB_IO, 5); // cycles 2..4, write in 3
        p.ldi(16, 0x03).out(PORTB_IO, 16); // write in 5
        p.sbi(PORTB_IO, 5).cbi(PORTB_IO, 0); // start at 6 and 8, write in 7 and 9
        p.sbic(PORTB_IO, 5).nop(); // cycle 10, not skipped
        p.sbis(PORTB_IO, 5).nop(); // cycle 12, skipped
        p.input(17, PORTB_IO); // cycle 14
        p.sts(0x0025, 0); // PORTB in data space: starts at 15, write in 16
        p.halt();
    });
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
    let mut mcu = build(|p| {
        p.ldi(16, 0x87).sts(0x007A, 16); // ADCSRA: start the ADC
        p.halt();
    });
    assert_eq!(mcu.run(100), Err(Fault::Unmodelled { what: "ADCSRA" }));
    let mut mcu = build(|p| {
        p.input(16, 0x2C); // SPCR, through the I/O space
    });
    assert_eq!(mcu.run(100), Err(Fault::Unmodelled { what: "SPCR" }));
    let mut mcu = build(|p| {
        p.input(16, 0x00); // data address 0x20: reserved
    });
    assert_eq!(mcu.run(100), Err(Fault::Unmodelled { what: "a reserved I/O register" }));

    // Opting in, for comparing against simulators that do this, makes them
    // plain memory.
    let mut mcu = build(|p| {
        p.ldi(16, 0x87).sts(0x007A, 16).sbi(0x00, 3).lds(17, 0x007A).input(18, 0x00);
        p.halt();
    });
    mcu.mem.unmodelled_io_as_memory();
    run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[17], mcu.cpu.r[18]), (0x87, 0x08));
}

/// DS40002061B section 8.5.1: the general purpose I/O registers store
/// anything, and GPIOR0 is bit-accessible.
#[test]
fn general_purpose_io_registers_store_anything() {
    let mut mcu = build(|p| {
        p.sbi(0x1E, 5).ldi(16, 0x5A).out(0x2A, 16).ldi(16, 0xA5).sts(0x004B, 16);
        p.input(17, 0x1E).input(18, 0x2A).lds(19, 0x004B);
        p.halt();
    });
    run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[17], mcu.cpu.r[18], mcu.cpu.r[19]), (0x20, 0x5A, 0xA5));
}

/// A debugger reaches SRAM directly and the I/O registers through their
/// peripherals, and a register without a model is the same fault as when
/// the firmware touches it.
#[test]
fn a_debugger_reads_and_writes_sram_and_registers() {
    let mut mcu = build(|p| {
        p.halt();
    });
    mcu.write(0x0200, Size::Half, 0x1234).unwrap();
    assert_eq!((mcu.mem.peek(0x0200), mcu.mem.peek(0x0201)), (Some(0x34), Some(0x12)));
    assert_eq!(mcu.read(0x0200, Size::Half), Ok(0x1234));

    mcu.write(0x003E, Size::Byte, 0xA5).unwrap(); // GPIOR0
    assert_eq!(mcu.read(0x003E, Size::Byte), Ok(0xA5));

    assert_eq!(mcu.read(0x007A, Size::Byte), Err(Fault::Unmodelled { what: "ADCSRA" }));
    assert_eq!(mcu.read(0x0900, Size::Byte), Err(Fault::BadDataAddress { addr: 0x0900 }));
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
    let mut program = Asm::new();
    program.nop().nop().halt();
    let mut mcu = mcu_with(&program.words);
    let cycles = run_to_halt(&mut mcu);
    assert!(cycles > 0);
    let data = program.words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0, data }]).unwrap();
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (0, cycles));
}

#[test]
fn faults_stop_execution_at_the_faulting_instruction() {
    // Running into erased flash.
    let mut mcu = build(|p| {
        p.nop();
    });
    assert_eq!(mcu.run(100), Err(Fault::InvalidOpcode { pc: 1, opcode: 0xFFFF }));
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (1, 1));
    assert_eq!(mcu.step(), Err(Fault::InvalidOpcode { pc: 1, opcode: 0xFFFF }));

    // Reserved encodings.
    for opcode in [0x0001, 0x9003, 0x9204, 0x9404, 0x940B, 0x9419, 0x95F8, 0xF808, 0xFE08] {
        assert_eq!(
            mcu_with(&[opcode]).step(),
            Err(Fault::InvalidOpcode { pc: 0, opcode: u32::from(opcode) }),
            "{opcode:#06x}"
        );
    }

    // Real instructions that are not modelled yet.
    for (opcode, what) in [(0x9598, "BREAK"), (0x95E8, "SPM")] {
        assert_eq!(mcu_with(&[opcode]).step(), Err(Fault::Unsupported { pc: 0, what }));
    }

    // Data access past the end of RAM.
    let mut mcu = build(|p| {
        p.nop().sts(RAM_END + 1, 0);
    });
    assert_eq!(mcu.run(100), Err(Fault::BadDataAddress { addr: 0x0900 }));
    assert_eq!(mcu.cpu.pc, 1);

    // LPM past the end of flash.
    let mut mcu = build(|p| {
        p.ldi(30, 0x00).ldi(31, 0x80).lpm_r0();
    });
    assert_eq!(mcu.run(100), Err(Fault::BadProgramAddress { word_addr: 0x4000 }));
}

#[test]
fn run_stops_at_the_cycle_limit() {
    let mut mcu = build(|p| {
        let top = p.here();
        p.nop().rjmp(top);
    });
    assert_eq!(mcu.run(30), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 30);
}

// ---- interrupts, Timer0 and sleep ----
//
// The expected cycle numbers below are worked out by hand from the timing
// rules stated in timer0.rs. They check that the machine applies those rules
// consistently, not that the rules match silicon.

const TCCR0B_IO: u16 = 0x25;
const TIFR0_IO: u16 = 0x15;
const TCNT0_IO: u16 = 0x26;
const SMCR_IO: u16 = 0x33;
const TIMSK0_ADDR: u16 = 0x6E;
const VECTOR_COMPA: u16 = 14 * 2;
const VECTOR_OVF: u16 = 16 * 2;

/// A program with interrupt vectors. `handlers` gives the code for the
/// Timer0 compare-A and overflow handlers; `main` starts right after them.
/// Unused vectors stay erased, so a stray interrupt faults.
fn build_with_vectors(compa: fn(&mut Asm), ovf: fn(&mut Asm), main: fn(&mut Asm)) -> Standalone {
    build(|p| {
        p.jmp(0x40);
        while p.here() < VECTOR_COMPA {
            p.word(0xFFFF);
        }
        p.jmp(0x30); // compare-A handler
        while p.here() < VECTOR_OVF {
            p.word(0xFFFF);
        }
        p.jmp(0x38); // overflow handler
        for (addr, code) in [(0x30, compa), (0x38, ovf), (0x40, main)] {
            while p.here() < addr {
                p.word(0xFFFF);
            }
            code(p);
            assert!(p.here() <= addr + 8 || addr == 0x40, "handler too long");
        }
    })
}

fn no_handler(_: &mut Asm) {}

fn step_until_pc(mcu: &mut Standalone, pc: u16) {
    for _ in 0..100_000 {
        mcu.step().unwrap();
        if mcu.cpu.pc == u32::from(pc) {
            return;
        }
    }
    panic!("never reached {pc:#x}");
}

#[test]
fn timer_overflow_interrupt_arrives_on_the_expected_cycle() {
    let mut mcu = build_with_vectors(
        no_handler,
        |p| {
            p.inc(20).reti();
        },
        |p| {
            p.ldi(16, 1); // 3..4
            p.out(TCCR0B_IO, 16); // 4..5: the timer runs from edge 5, so TCNT0 = cycle - 5
            p.sts(TIMSK0_ADDR, 16); // 5..7: overflow interrupt enabled
            p.sei(); // 7..8
            p.halt(); // 8..10, 10..12, ...: instruction boundaries on even cycles
        },
    );
    // The counter reaches 0xFF at cycle 260 and wraps at edge 261, raising
    // the flag. The interrupt logic sees it from 262, which is a boundary of
    // the idle loop. The handler starts 3 cycles after that boundary, 4
    // after the flag: DS40002061B section 7.7.1, "four clock cycles
    // minimum", and Microchip's simulator core agrees.
    step_until_pc(&mut mcu, VECTOR_OVF);
    assert_eq!(mcu.cycles(), 265);
    assert_eq!(mcu.cpu.sp, RAM_END - 2);
    assert!(!mcu.cpu.flag(I), "interrupts are disabled inside the handler");
    let cycles = mcu.cycles();
    let peripherals = &mut mcu.chip.io.peripherals;
    let timer0 = peripherals.find("TC0").unwrap();
    let tifr0 = peripherals.typed_mut::<Timer0>(timer0).read(0x35, cycles);
    assert_eq!(tifr0 & 1, 0, "taking the vector clears the flag");

    // Handler: jmp (3), inc (1), reti (4) -> back in the loop at 274. The
    // next overflow is at 261 + 256 = 517, taken at boundary 518.
    step_until_pc(&mut mcu, VECTOR_OVF);
    assert_eq!(mcu.cycles(), 522);
    assert_eq!(mcu.cpu.r[20], 1);

    // From here it repeats every 256 cycles. The run ends just as the
    // handler is entered for the 1002nd time, before its increment.
    assert_eq!(mcu.run(256 * 1000), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 522 + 256 * 1000);
    assert_eq!(mcu.cpu.pc, u32::from(VECTOR_OVF));
    assert_eq!(mcu.cpu.r[20], (1 + 1000) as u8);
}

#[test]
fn one_instruction_runs_after_sei_and_after_reti() {
    let mut mcu = build_with_vectors(
        |p| {
            p.inc(20).reti();
        },
        |p| {
            // Record r21 the first time only.
            p.sbrs(25, 0).mov(23, 21).ldi(25, 1).reti();
        },
        |p| {
            p.ldi(16, 1).out(TCCR0B_IO, 16);
            p.ldi(16, 0x03).sts(TIMSK0_ADDR, 16); // compare-A and overflow
            // Wait until both flags are raised: more than 256 cycles.
            p.ldi(17, 100);
            let wait = p.here();
            p.dec(17).brne(wait);
            p.sei();
            p.inc(21).inc(21).inc(21).inc(21);
            p.cli().halt();
        },
    );
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    // sei, one instruction (r21 = 1), compare-A handler (higher priority),
    // reti, one instruction (r21 = 2), overflow handler.
    assert_eq!(mcu.cpu.r[20], 1);
    assert_eq!(mcu.cpu.r[23], 2);
    assert_eq!(mcu.cpu.r[21], 4);
}

#[test]
fn polling_the_overflow_flag_sees_it_in_the_cycle_it_is_raised() {
    let mut mcu = build(|p| {
        p.jmp(2); // 0..3
        p.ldi(16, 1).out(TCCR0B_IO, 16); // TCNT0 = cycle - 5
        let poll = p.here();
        p.sbis(TIFR0_IO, 0).rjmp(poll); // reads at 5, 8, 11, ...
        p.sbi(TIFR0_IO, 0); // clear the overflow flag only
        p.input(18, TIFR0_IO).input(19, TCNT0_IO);
        p.halt();
    });
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    // The flag is raised at 261. The first poll at or after that is at 263:
    // skip (2 cycles), sbi (2), in (1) at 267, in (1) at 268.
    assert_eq!(mcu.cycles(), 269 + 2);
    assert_eq!(mcu.cpu.r[18], 0x06, "the compare flags (OCR = 0) are untouched by sbi");
    assert_eq!(mcu.cpu.r[19], ((268 - 5) % 256) as u8);
}

#[test]
fn sleep_skips_straight_to_the_wake_up_interrupt() {
    let mut mcu = build_with_vectors(
        no_handler,
        |p| {
            p.reti();
        },
        |p| {
            p.ldi(16, 5).out(TCCR0B_IO, 16); // clk/1024
            p.ldi(16, 1).sts(TIMSK0_ADDR, 16).out(SMCR_IO, 16); // idle mode, sleep enabled
            p.sei().word(0x9588); // sleep
            p.inc(21).cli().halt();
        },
    );
    // The timer counts at multiples of 1024, so it overflows at 256 * 1024.
    // The interrupt is visible one cycle later. The response takes four
    // cycles from the flag (DS40002061B section 7.7.1) and waking four more.
    step_until_pc(&mut mcu, VECTOR_OVF);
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

#[test]
fn sleep_needs_the_enable_bit_and_only_idle_mode_is_modelled() {
    // Without the sleep-enable bit, SLEEP is a one-cycle no-op.
    let mut mcu = build(|p| {
        p.word(0x9588).inc(21).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[21], mcu.cycles()), (1, 4));

    // Asleep with interrupts disabled: nothing can wake it.
    let mut mcu = build(|p| {
        p.ldi(16, 1).out(SMCR_IO, 16).word(0x9588).inc(21).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert!(mcu.cpu.sleeping);
    assert_eq!((mcu.cpu.r[21], mcu.cycles()), (0, 3));

    // Power-down mode.
    let mut mcu = build(|p| {
        p.ldi(16, 0b0101).out(SMCR_IO, 16).word(0x9588);
    });
    assert!(matches!(mcu.run(100), Err(Fault::Unmodelled { .. })));
    assert_eq!(mcu.cpu.pc, 2);
}

#[test]
fn unmodelled_timer_modes_stop_the_run() {
    let mut mcu = build(|p| {
        p.ldi(16, 0x03).out(0x24, 16); // TCCR0A: fast PWM
    });
    assert_eq!(mcu.run(100), Err(Fault::Unmodelled { what: "Timer0 PWM modes" }));
    assert_eq!(mcu.cpu.pc, 1);
}

#[test]
fn simulation_time_follows_the_cpu_clock() {
    use microsim_core::sim::Time;
    let mut mcu = build(|p| {
        let top = p.here();
        p.nop().nop().rjmp(top); // 4 cycles per iteration
    });
    assert_eq!(mcu.now(), Time::ZERO);
    assert_eq!(mcu.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 16_000);
    assert_eq!(mcu.now(), Time::from_ms(1));
    assert_eq!(mcu.time_of_cycle(1), Time::from_ps(62_500));
}

// ---- I/O ports and nets ----

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};

const PINB_IO: u16 = 0x03;
const DDRB_IO: u16 = 0x04;
const PORTB_IO: u16 = 0x05;
const PIND_IO: u16 = 0x09;
const PORTD_IO: u16 = 0x0B;

/// Time of a CPU cycle at 16 MHz.
fn cycle(n: u64) -> Time {
    Time::from_ps(n * 62_500)
}

#[test]
fn output_pins_change_at_the_end_of_the_writing_cycle() {
    let mut mcu = build(|p| {
        p.sbi(DDRB_IO, 5); // 0..2: output, low
        p.sbi(PORTB_IO, 5); // 2..4: high
        p.cbi(PORTB_IO, 5); // 4..6: low
        p.sbi(PINB_IO, 5); // 6..8: writing 1 to PINB toggles the pin
        p.cbi(PINB_IO, 5); // 8..10: no effect
        p.cbi(DDRB_IO, 5); // 10..12: input again, with PORTB5 still set: pull-up
        p.cbi(PORTB_IO, 5); // 12..14: plain input
        p.halt();
    });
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
    assert_eq!(mcu.pin("PA0"), None);
    assert_eq!(mcu.pin("PB8"), None);
}

/// The datasheet's "reading a software-assigned pin value": the instruction
/// right after the write still reads the old level, the one after that reads
/// the new one.
#[test]
fn pin_reads_lag_writes_by_one_instruction() {
    let mut mcu = build(|p| {
        p.ldi(16, 0xFF).out(DDRB_IO, 16); // all outputs, low from edge 2
        p.ldi(16, 0xA5).out(PORTB_IO, 16); // pins change at edge 4
        p.input(17, PINB_IO); // cycle 4: sampled half a cycle before edge 4
        p.input(18, PINB_IO); // cycle 5: sampled after the change
        p.input(19, PORTB_IO); // the register itself has no delay
        p.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[17], 0x00);
    assert_eq!(mcu.cpu.r[18], 0xA5);
    assert_eq!(mcu.cpu.r[19], 0xA5);
}

#[test]
fn external_drivers_are_read_through_the_synchroniser() {
    let mut mcu = build(|p| {
        let poll = p.here();
        p.sbis(PIND_IO, 2).rjmp(poll); // reads at cycles 0, 3, 6, ...
        p.input(20, PIND_IO);
        p.halt();
    });
    let pd2 = mcu.pin("PD2").unwrap();
    let button = mcu.nets_mut().add_driver(pd2);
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

#[test]
fn input_pull_ups_and_short_circuits() {
    let mut mcu = build(|p| {
        p.ldi(16, 0x0C).out(PORTD_IO, 16); // pull-ups on PD2 and PD3
        p.nop().input(20, PIND_IO);
        p.sbi(0x0A, 3); // DDRD: PD3 becomes an output driving high
        p.halt();
    });
    let pd2 = mcu.pin("PD2").unwrap();
    let pd3 = mcu.pin("PD3").unwrap();
    // A switch to ground on PD2, closed, and another on PD3, open for now.
    let switch2 = mcu.nets_mut().add_driver(pd2);
    let switch3 = mcu.nets_mut().add_driver(pd3);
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
    assert_eq!(mcu.run(100), Err(Fault::ShortCircuit { net: "PD3".into(), time }));
}

/// Firmware reading a button that has no pull-up: while the button is
/// open the pin floats, which reads as noise on hardware. That stops the
/// run unless the test allows it. The other pins of port D float too, but
/// nothing is connected to them.
#[test]
fn reading_a_floating_button_is_a_finding() {
    let program = |p: &mut Asm| {
        p.nop().input(20, PIND_IO);
        p.halt();
    };
    let mut mcu = build(program);
    let pd2 = mcu.pin("PD2").unwrap();
    mcu.nets_mut().add_driver(pd2); // the open button
    let Err(Fault::Finding { kind, net, by, .. }) = mcu.run(100) else { panic!("no finding") };
    assert_eq!((kind, net.as_str(), by), (FindingKind::FloatingInput, "PD2", "a PINx register"));

    let mut mcu = build(program);
    mcu.nets_mut().add_driver(pd2);
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.sim.findings().len(), 1);
    assert_eq!(mcu.sim.findings()[0].net, pd2);
}

#[test]
fn port_c_has_seven_pins() {
    let mut mcu = build(|p| {
        p.ldi(16, 0xFF).out(0x07, 16).out(0x08, 16); // DDRC, PORTC
        p.nop().input(20, 0x06).input(21, 0x07).input(22, 0x08);
        p.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]], [0x7F; 3]);
}

#[test]
fn settings_the_model_treats_as_fixed_are_faults_when_changed() {
    for (addr, value, what) in [
        (0x55, 0x10, "the global pull-up disable (PUD)"),
        (0x55, 0x02, "moving the interrupt vectors (IVSEL)"),
    ] {
        let mut mcu = build(|p| {
            p.ldi(16, value).sts(addr, 16);
        });
        assert_eq!(mcu.run(100), Err(Fault::Unmodelled { what }));
    }
    // The values that leave things as they are go through.
    let mut mcu = build(|p| {
        p.ldi(16, 0x01).sts(0x55, 16); // MCUCR: IVCE alone
        p.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
}

// ---- the clock prescaler ----

const CLKPR: u16 = 0x61;
const PS_PER_CYCLE: u64 = 62_500;

#[test]
fn the_clock_prescaler_slows_the_cpu_clock_from_the_edge_after_the_write() {
    let mut mcu = build(|p| {
        p.ldi(16, 0x80); //     cycle 0
        p.sts(CLKPR, 16); //    cycles 1 and 2: CLKPCE is set at edge 3
        p.ldi(16, 0x03); //     cycle 3
        p.sts(CLKPR, 16); //    cycles 4 and 5: division by 8 written at edge 6
        p.ldi(17, 0x20); //     cycle 6, the last at 16 MHz
        p.out(0x04, 17); //     cycle 7: PB5 becomes an output at edge 8
        p.out(0x05, 17); //     cycle 8: and goes high at edge 9
        p.lds(20, CLKPR);
        p.halt();
    });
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
    let mut mcu = build(|p| {
        p.ldi(16, 0x03).sts(CLKPR, 16).ldi(16, 0x83).sts(CLKPR, 16).lds(20, CLKPR).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.chip.clock().hz()), (0, 16_000_000));
}

#[test]
fn clock_prescaler_settings_that_cannot_be_modelled_are_faults() {
    let set = |source_hz: u64, clkps: u8| {
        let mut asm = Asm::new();
        asm.ldi(16, 0x80).ldi(17, clkps).sts(CLKPR, 16).sts(CLKPR, 17).halt();
        let mut mcu = Standalone::new(source_hz);
        let bytes: Vec<u8> = asm.words.iter().flat_map(|w| w.to_le_bytes()).collect();
        mcu.mem.load_flash(0, &bytes).unwrap();
        mcu.run(100)
    };
    assert_eq!(set(16_000_000, 8), Ok(Stop::Halted));
    assert_eq!(
        set(16_000_000, 9),
        Err(Fault::Unmodelled { what: "a reserved clock prescaler setting (CLKPS)" })
    );
    assert_eq!(
        set(1_000_000, 8),
        Err(Fault::Unmodelled { what: "a prescaled clock that is not a whole number of hertz" })
    );
}

/// Timer0 overflows wake the CPU, and the handler toggles PB5. The timer is
/// started before the clock is divided by `2^clkps`, so its first wake-up
/// is already waiting when the frequency changes. Returns the times of the
/// toggles and the clock.
fn toggle_on_overflow(clkps: u8) -> (Vec<Time>, Clock) {
    let mut mcu = build_with_vectors(
        no_handler,
        |p| {
            p.sbi(0x03, 5).reti(); // PINB: toggle
        },
        |p| {
            p.ldi(16, 0x20).out(0x04, 16); //   cycles 3 and 4, after the 3 of the reset jump
            p.ldi(16, 1).out(TCCR0B_IO, 16); // cycles 5 and 6
            p.sts(TIMSK0_ADDR, 16); //          cycles 7 and 8
            p.out(SMCR_IO, 16); //              cycle 9
            p.ldi(16, 0x80).ldi(17, 0); //      cycles 10 and 11; r17 is patched below
            p.sts(CLKPR, 16); //                cycles 12 and 13
            p.sts(CLKPR, 17); //                cycles 14 and 15: written at edge 16
            p.sei();
            let sleep = p.here();
            p.word(0x9588).rjmp(sleep);
        },
    );
    // ldi r17, clkps
    let ldi = 0x40 + 8;
    assert_eq!(mcu.mem.flash_word(ldi), Some(0xE010));
    mcu.mem.load_flash(ldi * 2, &[0x10 | clkps]).unwrap();

    assert_eq!(mcu.run_until(Time::from_ms(2)), Ok(Stop::Deadline));
    let nets = mcu.nets();
    let toggles =
        nets.history(mcu.pin("PB5").unwrap())[2..].iter().map(|&(time, _)| time).collect();
    (toggles, mcu.chip.clock().clone())
}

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
    mcu.load(&[microsim_loader::Segment { addr: 0, data: vec![0; 4] }]).unwrap();
    assert_eq!(mcu.cpu.pc, 0);
}

// ---- chips on a board ----

/// Two chips whose pins are on one net of the board, as a board's wiring
/// connects them: one drives PD5 high, the other reads it on its PC0.
#[test]
fn chips_on_a_board_share_the_nets_it_gives_their_pins() {
    use super::mega::Config;
    use microsim_core::sim::{Sim, Time};

    let mut sim = Sim::new();
    let wire = sim.nets_mut().add("wire");
    let driver = Mcu::add_to(&mut sim, Config::from(16_000_000).with_pin("PD5", wire));
    let reader = Mcu::add_to(&mut sim, Config::from(16_000_000).with_pin("PC0", wire));
    let mut load = |id: microsim_core::sim::Id<Mcu>, program: fn(&mut Asm)| {
        let mut asm = Asm::new();
        program(&mut asm);
        let bytes: Vec<u8> = asm.words.iter().flat_map(|w| w.to_le_bytes()).collect();
        sim.get_mut(id).mem.load_flash(0, &bytes).unwrap();
    };
    load(driver, |p| {
        p.sbi(0x0A, 5).sbi(0x0B, 5).halt(); // DDRD5, PORTD5
    });
    load(reader, |p| {
        for _ in 0..10 {
            p.nop();
        }
        p.input(20, 0x06).halt(); // PINC
    });

    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Halted));
    assert_eq!(sim.get(driver).pin("PD5"), Some(wire));
    assert_eq!(sim.get(reader).pin("PC0"), Some(wire));
    assert_eq!(sim.get(reader).cpu.r[20] & 1, 1, "the reader sees the driver's pin");
}

/// A board can only wire the pins the chip has. Port C has no PC7.
#[test]
#[should_panic(expected = "the ATmega328P has no pin PC7 to put on a net of the board")]
fn a_board_cannot_wire_a_pin_the_chip_lacks() {
    use super::mega::Config;

    let mut sim = microsim_core::sim::Sim::new();
    let wire = sim.nets_mut().add("wire");
    Mcu::add_to(&mut sim, Config::from(16_000_000).with_pin("PC7", wire));
}

// ---- images: one program for many chips ----

/// The program, as the segments of an ELF file would hold it.
fn segments(program: impl FnOnce(&mut Asm)) -> Vec<Segment> {
    let mut asm = Asm::new();
    program(&mut asm);
    vec![Segment { addr: 0, data: asm.words.iter().flat_map(|w| w.to_le_bytes()).collect() }]
}

/// Chips loaded from one image keep one copy of its flash between them,
/// and each runs the program.
#[test]
fn chips_loaded_from_one_image_share_its_flash() {
    use super::atmega328p::device;
    use super::mega::{Image, Mega};

    let program = segments(|p| {
        p.ldi(16, 0x2A).halt();
    });
    let image = Image::new(device(), &program).unwrap();
    let mut chips: Vec<Standalone> = (0..3).map(|_| Standalone::new(16_000_000)).collect();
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

    let program = segments(|p| {
        p.ldi(16, 0x2A).halt();
    });
    let image = Image::new(device(), &program).unwrap();
    let mut changed = Standalone::new(16_000_000);
    let mut other = Standalone::new(16_000_000);
    changed.load_image(&image).unwrap();
    other.load_image(&image).unwrap();
    let patch = segments(|p| {
        p.ldi(16, 0x2B);
    });
    changed.mem.load_flash(0, &patch[0].data).unwrap();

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

    let mut program = segments(|p| {
        p.halt();
    });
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
    Standalone::new(16_000_000).load_image(&image).unwrap();
}

// ---- chips that share a net ----

/// Two chips with PD5 on one net that the board pulls up, running `first`
/// and `second`, until both have halted. The net's history.
fn share_a_net(
    hz: [u64; 2],
    first: fn(&mut Asm),
    second: fn(&mut Asm),
) -> Vec<(microsim_core::sim::Time, microsim_core::sim::net::Level)> {
    use super::mega::Config;
    use microsim_core::sim::net::Drive;
    use microsim_core::sim::{Sim, Time};

    let mut sim = Sim::new();
    let wire = sim.add_net("wire");
    let pull_up = sim.add_driver(wire);
    sim.drive(pull_up, Drive::PullUp);
    for (hz, program) in hz.into_iter().zip([first, second]) {
        let id = Mcu::add_to(&mut sim, Config::from(hz).with_pin("PD5", wire));
        let mut asm = Asm::new();
        program(&mut asm);
        let bytes: Vec<u8> = asm.words.iter().flat_map(|w| w.to_le_bytes()).collect();
        sim.get_mut(id).mem.load_flash(0, &bytes).unwrap();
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
        |p| {
            p.nop().nop().sbi(0x0A, 5).halt(); // DDRD5: low from edge 4
        },
        |p| {
            p.ldi(16, 0x20).out(0x0A, 16); // DDRD5: low from edge 2
            p.out(0x0A, 1).halt(); // r1 is 0: released from edge 3
        },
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
        |p| {
            p.sbi(0x0A, 5).halt(); // DDRD5: low from its edge 2, at 2 us
        },
        |p| {
            p.ldi(16, 0x20).out(0x0A, 16); // low from its edge 2, at 125 ns
            p.out(0x0A, 1).halt(); // released from its edge 3
        },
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
