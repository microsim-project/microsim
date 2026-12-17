//! The core against the W65C02S datasheet of 2022-04-08, cited below as
//! "the datasheet".
//!
//! Where the datasheet says nothing, or another source disagrees with it,
//! the comment over the test names the sources and what each says.

use microsim_asm::w65c02_asm;
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::parse_ihex;

use crate::cpu::flag;
use crate::{Access, Answer, Bus, Cpu, Inputs, Registers, Step};

/// `fault` in U1, the board of `sbc.toml` under test.
pub(crate) fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some("W65C02S-SBC".into()) };
    Fault::Component { component, fault }
}

/// The fault of U1, the board under test, that `fault` is.
pub(crate) fn of_u1(fault: Fault) -> ComponentFault {
    let Fault::Component { component, fault } = fault else { panic!("not U1's: {fault}") };
    assert_eq!(component.reference, "U1");
    fault
}

/// 64 KiB of RAM with a program in it, recording every bus cycle as
/// `(address, value, write)`. Accesses to `io` are left to the test.
struct Board {
    memory: Vec<u8>,
    cycles: Vec<(u16, u8, bool)>,
    io: Option<u16>,
    inputs: Box<dyn Fn(u64) -> Inputs>,
}

impl Board {
    fn new(hex: &str) -> Board {
        let mut memory = vec![0; 0x10000];
        for segment in parse_ihex(hex).unwrap() {
            let start = segment.addr as usize;
            memory[start..start + segment.data.len()].copy_from_slice(&segment.data);
        }
        Board { memory, cycles: Vec::new(), io: None, inputs: Box::new(|_| Inputs::default()) }
    }

    fn with_inputs(mut self, inputs: impl Fn(u64) -> Inputs + 'static) -> Board {
        self.inputs = Box::new(inputs);
        self
    }

    fn reads(&self) -> Vec<u16> {
        self.cycles.iter().map(|&(addr, _, _)| addr).collect()
    }
}

impl Bus for Board {
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        if self.io == Some(addr) {
            return Ok(Answer::Io);
        }
        let value = self.memory[usize::from(addr)];
        self.cycles.push((addr, value, false));
        Ok(Answer::Now(value))
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        if self.io == Some(addr) {
            return Ok(Answer::Io);
        }
        self.memory[usize::from(addr)] = value;
        self.cycles.push((addr, value, true));
        Ok(Answer::Now(()))
    }

    fn inputs(&mut self, cycle: u64) -> Inputs {
        (self.inputs)(cycle)
    }
}

/// A core with defined registers, about to run the program at 0x8000.
fn ready() -> Cpu {
    Cpu::with_registers(Registers { s: 0xFF, p: 0x04, pc: 0x8000, ..Registers::default() })
}

/// The cycles of each of the next `n` steps, which must all run.
fn steps(cpu: &mut Cpu, board: &mut Board, n: usize) -> Vec<u32> {
    (0..n)
        .map(|_| match cpu.step(board).unwrap() {
            Step::Ran(cycles) => cycles,
            step => panic!("{step:?}"),
        })
        .collect()
}

/// The cycles of the next step, which must run.
fn step(cpu: &mut Cpu, board: &mut Board) -> u32 {
    steps(cpu, board, 1)[0]
}

/// A program at 0x8000 that runs from reset, with handlers for the
/// interrupts that store a marker and return.
fn with_handlers() -> Board {
    Board::new(w65c02_asm!(
        r#"
        reset:
            ldx #$FF
            txs
            lda #$01
            cli
            nop
            nop
            nop
            wai
            nop
            stp
        irq:
            inc $10
            rti
        nmi:
            inc $11
            rti
        .segment "VECTORS"
            .word nmi, reset, irq
        "#
    ))
}

// ---- reset ----

/// The reset sequence lasts seven cycles and loads the PC from 0xFFFC and
/// 0xFFFD.
///
/// The datasheet, section 3.11.
#[test]
fn reset_takes_seven_cycles_and_loads_the_reset_vector() {
    let mut board = with_handlers();
    let mut cpu = Cpu::new();
    assert_eq!(step(&mut cpu, &mut board), 7);
    assert_eq!(cpu.registers().pc, 0x8000);
    assert_eq!(&board.reads()[5..], [0xFFFC, 0xFFFD]);
}

/// Reset sets I and clears D, and leaves the rest of P to the firmware.
///
/// The datasheet, section 3.11.
#[test]
fn reset_sets_i_and_clears_d() {
    let mut board = with_handlers();
    let mut cpu = Cpu::with_registers(Registers { p: flag::D, ..Registers::default() });
    cpu.reset();
    step(&mut cpu, &mut board);
    let p = cpu.registers().p;
    assert_eq!(p & (flag::D | flag::I), flag::I);
}

/// Using a register before firmware sets it is a fault.
///
/// The datasheet, section 3.11: after reset the registers but D and I are
/// "initialized by software".
#[test]
fn a_register_used_before_firmware_sets_it_is_undefined() {
    let programs = [
        w65c02_asm!("pha"),
        w65c02_asm!("txa"),
        w65c02_asm!("iny"),
        w65c02_asm!("tsx"),
        w65c02_asm!("lda #1\n adc #1"),
        w65c02_asm!("bcc *"),
        w65c02_asm!("bne *"),
    ];
    for program in programs {
        let mut board = Board::new(program);
        board.memory[0xFFFC..0xFFFE].copy_from_slice(&[0x00, 0x80]);
        let mut cpu = Cpu::new();
        step(&mut cpu, &mut board);
        let fault = loop {
            match cpu.step(&mut board) {
                Ok(Step::Ran(_)) => {}
                Ok(step) => panic!("{step:?}"),
                Err(fault) => break fault,
            }
        };
        assert!(matches!(fault, ComponentFault::Undefined { .. }), "{program}: {fault}");
    }
}

/// A register that firmware has set, here A, S and C, is used without a fault.
///
/// The datasheet, section 3.11.
#[test]
fn a_register_set_by_firmware_is_defined() {
    let mut board = Board::new(w65c02_asm!(
        "
            ldx #$FF
            txs
            lda #$01
            pha
            clc
            adc #$01
            bcc *
        "
    ));
    board.memory[0xFFFC..0xFFFE].copy_from_slice(&[0x00, 0x80]);
    let mut cpu = Cpu::new();
    steps(&mut cpu, &mut board, 8);
    assert_eq!(cpu.registers().a, 2);
}

// ---- interrupts ----

/// IRQB pushes the PC and P, sets I and loads the PC from 0xFFFE.
///
/// P is pushed with B clear, which tells it from BRK. The datasheet, section
/// 3.4 and figure 2-2.
#[test]
fn irq_pushes_pc_and_p_and_loads_the_irq_vector() {
    let mut board = with_handlers().with_inputs(|_| Inputs { irq: true, nmi: false });
    let mut cpu = ready();
    // LDX, TXS, LDA, CLI and the first NOP.
    steps(&mut cpu, &mut board, 5);
    let pc = cpu.registers().pc;
    assert_eq!(step(&mut cpu, &mut board), 7, "the entry");
    assert_eq!(cpu.registers().pc, 0x800C, "the handler");
    assert_ne!(cpu.registers().p & flag::I, 0);
    let pushed = &board.memory[0x1FD..0x200];
    assert_eq!(pushed[1..], pc.to_le_bytes());
    assert_eq!(pushed[0] & (flag::B | flag::ONE), flag::ONE);
}

/// IRQB is level-sensitive and I disables it.
///
/// The datasheet, section 3.4.
#[test]
fn irq_is_ignored_while_i_is_set() {
    let mut board =
        Board::new(w65c02_asm!("nop\n nop")).with_inputs(|_| Inputs { irq: true, nmi: false });
    let mut cpu = ready();
    steps(&mut cpu, &mut board, 2);
    assert_eq!(cpu.registers().pc, 0x8002);
}

/// Interrupts clear D.
///
/// The datasheet, table 7-1.
#[test]
fn an_interrupt_clears_d() {
    let mut board = Board::new(w65c02_asm!("sed\n cli\n nop"))
        .with_inputs(|_| Inputs { irq: true, nmi: false });
    let mut cpu = ready();
    steps(&mut cpu, &mut board, 4);
    assert_eq!(cpu.registers().p & flag::D, 0);
}

/// The instruction after CLI runs before a pending interrupt.
///
/// An interrupt asserted before an instruction's last cycle is taken after it,
/// and CLI changes I too late for the sample in its own last cycle. The
/// datasheet does not say in which cycle the core samples IRQB. This is when
/// the NMOS 6502 samples it, from analyses of its circuit, and it is
/// unconfirmed for the W65C02S.
#[test]
fn the_instruction_after_cli_runs_before_a_pending_irq() {
    let mut board = with_handlers().with_inputs(|_| Inputs { irq: true, nmi: false });
    let mut cpu = ready();
    // LDX, TXS, LDA, CLI.
    steps(&mut cpu, &mut board, 4);
    assert_eq!(cpu.registers().pc, 0x8006);
    steps(&mut cpu, &mut board, 1);
    assert_eq!(cpu.registers().pc, 0x8007, "the NOP after CLI");
}

/// A falling edge of NMIB requests an interrupt, and NMIB held low requests no
/// more.
///
/// The handler is at the vector at 0xFFFA. The datasheet, section 3.6 and table
/// 3-1.
#[test]
fn nmi_is_taken_once_for_each_falling_edge() {
    let mut board = with_handlers().with_inputs(|cycle| Inputs { irq: false, nmi: cycle >= 8 });
    let mut cpu = ready();
    // LDX, TXS, LDA, CLI, NOP: NMIB falls in the NOP.
    steps(&mut cpu, &mut board, 5);
    step(&mut cpu, &mut board);
    assert_eq!(cpu.registers().pc, 0x800F, "the NMI handler");
    // The handler, INC and RTI, then the next two NOPs, with NMIB still
    // low.
    steps(&mut cpu, &mut board, 4);
    assert_eq!(board.memory[0x11], 1);
    assert_eq!(cpu.registers().pc, 0x8009);
}

/// BRK is two bytes, so the return address skips its second byte, and it
/// pushes P with B set.
///
/// The handler is at the vector at 0xFFFE. The datasheet, table 4-1 note 5,
/// figure 2-2 and table 3-1.
#[test]
fn brk_skips_a_byte_and_pushes_p_with_b_set() {
    let mut board = Board::new(w65c02_asm!(
        r#"
            brk
            .byte $EA
        handler:
            stp
        .segment "VECTORS"
            .word 0, 0, handler
        "#
    ));
    let mut cpu = ready();
    assert_eq!(step(&mut cpu, &mut board), 7);
    assert_eq!(cpu.registers().pc, 0x8002);
    assert_eq!(board.memory[0x1FE..0x200], [0x02, 0x80]);
    assert_eq!(board.memory[0x1FD] & flag::B, flag::B);
}

/// RTI returns to the interrupted code with the flags it had, I clear again,
/// in six cycles.
///
/// The datasheet, section 3.4: "When Return from Interrupt (RTI) is executed
/// the (I) flag is restored". Table 6-4 has RTI restore every flag, and table
/// 4-1 gives stack instructions 3 to 7 cycles.
#[test]
fn rti_returns_to_the_interrupted_code_with_its_flags() {
    // IRQB is released in the handler.
    let mut board = with_handlers().with_inputs(|cycle| Inputs { irq: cycle < 12, nmi: false });
    let mut cpu = ready();
    // LDX, TXS, LDA, CLI, NOP, the entry, INC.
    steps(&mut cpu, &mut board, 7);
    assert_eq!(step(&mut cpu, &mut board), 6, "RTI");
    assert_eq!(cpu.registers().pc, 0x8007);
    assert_eq!(cpu.registers().p & flag::I, 0);
}

// ---- WAI and STP ----

/// WAI stops the core until an interrupt, which it then takes.
///
/// The datasheet, sections 3.4 and 3.10.
#[test]
fn wai_waits_for_an_interrupt() {
    let mut board = with_handlers().with_inputs(|cycle| Inputs { irq: cycle >= 100, nmi: false });
    let mut cpu = ready();
    // LDX, TXS, LDA, CLI, three NOPs and WAI.
    steps(&mut cpu, &mut board, 8);
    assert!(cpu.is_asleep());
    assert_eq!(cpu.step(&mut board).unwrap(), Step::Idle);
    cpu.skip_until(100);
    assert_eq!(step(&mut cpu, &mut board), 7, "the entry");
    assert_eq!(cpu.registers().pc, 0x800C);
}

/// With I set, IRQB ends WAI and the core goes on with the next instruction,
/// without the interrupt.
///
/// The datasheet does not say what WAI does with I set. This follows what WDC's
/// other documents and common use say, and is unconfirmed on hardware.
#[test]
fn wai_with_i_set_goes_on_without_the_interrupt() {
    let mut board = Board::new(w65c02_asm!("wai\n lda #$2A"))
        .with_inputs(|cycle| Inputs { irq: cycle >= 50, nmi: false });
    let mut cpu = ready();
    step(&mut cpu, &mut board);
    assert_eq!(cpu.step(&mut board).unwrap(), Step::Idle);
    cpu.skip_until(50);
    step(&mut cpu, &mut board);
    assert_eq!(cpu.registers().a, 0x2A);
}

/// STP stops the core until a reset.
///
/// The datasheet, table 6-4.
#[test]
fn stp_stops_the_core_until_a_reset() {
    let mut board = with_handlers().with_inputs(|_| Inputs { irq: true, nmi: true });
    let mut cpu = ready();
    board.memory[0x8000] = 0xDB;
    step(&mut cpu, &mut board);
    assert_eq!(cpu.step(&mut board).unwrap(), Step::Idle);
    cpu.reset();
    assert_eq!(step(&mut cpu, &mut board), 7);
    assert!(!cpu.is_asleep());
}

// ---- cycles and bus cycles ----

/// Each addressing mode takes its cycles, without a page crossed.
///
/// The datasheet, table 4-1.
#[test]
fn each_addressing_mode_takes_its_cycles() {
    let mut board = Board::new(w65c02_asm!(
        "
            lda $1234       ; absolute
            jmp next        ; absolute
        next:
            jmp ($1240,x)   ; absolute indexed indirect
        "
    ));
    board.memory[0x1240..0x1242].copy_from_slice(&[0x00, 0x90]);
    board.memory[0x9000..0x9009].copy_from_slice(&[
        0xBD, 0x00, 0x12, // lda $1200,x
        0xB9, 0x00, 0x12, // lda $1200,y
        0x6C, 0x40, 0x12, // jmp ($1240)
    ]);
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 3), [4, 3, 6]);
    assert_eq!(steps(&mut cpu, &mut board, 3), [4, 4, 6]);

    let mut board = Board::new(w65c02_asm!(
        "
            asl a           ; accumulator
            lda #1          ; immediate
            clc             ; implied
            bcs *           ; relative, not taken
            pha             ; stack
            lda $12         ; zero page
            lda ($12,x)     ; zero page indexed indirect
            lda $12,x       ; zero page indexed with x
            ldx $12,y       ; zero page indexed with y
            lda ($12)       ; zero page indirect
            lda ($12),y     ; zero page indirect indexed with y
        "
    ));
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 11), [2, 2, 2, 2, 3, 3, 6, 4, 4, 5, 5]);
}

/// Crossing a page while indexing takes a cycle more, in which the core reads
/// the instruction's last byte.
///
/// The datasheet, table 4-1 note 1 and table 7-1.
#[test]
fn crossing_a_page_reads_the_last_byte_of_the_instruction() {
    let mut board = Board::new(w65c02_asm!("ldx #$10\n lda $12F8,x"));
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 2), [2, 5]);
    assert_eq!(board.reads()[2..], [0x8002, 0x8003, 0x8004, 0x8004, 0x1308]);
}

/// STA a,x takes the extra cycle whether or not it crosses a page.
///
/// The datasheet, table 4-1 note 1.
#[test]
fn sta_absolute_x_always_takes_the_extra_cycle() {
    let mut board = Board::new(w65c02_asm!("ldx #1\n sta $1200,x"));
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 2), [2, 5]);
}

/// A taken branch takes a cycle more, and one more again to another page.
///
/// The datasheet, table 4-1 note 2.
#[test]
fn a_taken_branch_takes_a_cycle_more_and_another_across_a_page() {
    let mut board = Board::new(w65c02_asm!(
        "
            bra near
        near:
            .res $F0, $EA
            bra far
            .res $10, $EA
        far:
            nop
        "
    ));
    let mut cpu = ready();
    assert_eq!(step(&mut cpu, &mut board), 3);
    cpu.st.pc = 0x80F2;
    assert_eq!(step(&mut cpu, &mut board), 4);
    assert_eq!(cpu.registers().pc, 0x8104);
}

/// A read-modify-write instruction reads twice and writes once.
///
/// With an absolute indexed address within a page it takes six cycles. The
/// datasheet, table 7-1 and section 3.5.
#[test]
fn read_modify_write_reads_twice_and_writes_once() {
    let mut board = Board::new(w65c02_asm!("ldx #1\n asl $1200,x"));
    board.memory[0x1201] = 0x40;
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 2), [2, 6]);
    let last: Vec<_> = board.cycles[5..].to_vec();
    assert_eq!(last, [(0x1201, 0x40, false), (0x1201, 0x40, false), (0x1201, 0x80, true)]);
}

/// INC and DEC a,x take seven cycles within a page.
///
/// Not settled: the datasheet's table 7-1 gives six cycles for a
/// read-modify-write instruction with an absolute indexed address within a
/// page, and does not name INC and DEC apart. SingleStepTests' wdc65c02 set has
/// seven for INC and DEC, and six for ASL, LSR, ROL and ROR. This follows
/// SingleStepTests. Unconfirmed on hardware.
#[test]
fn inc_and_dec_absolute_x_take_seven_cycles_within_a_page() {
    let mut board = Board::new(w65c02_asm!("ldx #1\n inc $1200,x\n dec $1200,x"));
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 3), [2, 7, 7]);
}

/// JMP (a) with the pointer at the end of a page takes the high byte from the
/// next page, unlike the NMOS 6502, in six cycles.
///
/// The datasheet, tables 4-1 and 7-1.
#[test]
fn jmp_indirect_takes_the_high_byte_from_the_next_page() {
    let mut board = Board::new(w65c02_asm!("jmp ($12FF)"));
    board.memory[0x12FF] = 0x34;
    board.memory[0x1300] = 0x92;
    board.memory[0x1200] = 0xFF;
    let mut cpu = ready();
    assert_eq!(step(&mut cpu, &mut board), 6);
    assert_eq!(cpu.registers().pc, 0x9234);
}

// ---- decimal mode ----

/// In decimal mode ADC gives a BCD result with valid N, Z and C, and takes a
/// cycle more.
///
/// The datasheet, table 7-1.
#[test]
fn decimal_adc_has_valid_flags_and_takes_a_cycle_more() {
    let mut board = Board::new(w65c02_asm!("sed\n clc\n lda #$99\n adc #$01"));
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 4), [2, 2, 2, 3]);
    let p = cpu.registers().p;
    assert_eq!(cpu.registers().a, 0x00);
    assert_eq!(p & (flag::Z | flag::C | flag::N), flag::Z | flag::C);
}

/// In decimal mode SBC gives a BCD result, and takes a cycle more.
///
/// The datasheet, table 7-1.
#[test]
fn decimal_sbc_gives_a_bcd_result_and_takes_a_cycle_more() {
    let mut board = Board::new(w65c02_asm!("sed\n sec\n lda #$10\n sbc #$01"));
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 4), [2, 2, 2, 3]);
    assert_eq!(cpu.registers().a, 0x09);
    assert_eq!(cpu.registers().p & flag::C, flag::C);
}

// ---- instructions ----

/// BIT # sets Z only.
///
/// Not settled: the datasheet's table 6-4 gives BIT N and V from the operand's
/// bits 7 and 6 in every mode, immediate included. SingleStepTests' wdc65c02
/// set leaves N and V alone for BIT #, and Klaus Dormann's 65C02 extended
/// opcodes test checks that it does. This follows those two. Unconfirmed on
/// hardware here.
#[test]
fn bit_immediate_sets_only_z() {
    let mut board = Board::new(w65c02_asm!("clv\n lda #$01\n bit #$C0"));
    let mut cpu = ready();
    steps(&mut cpu, &mut board, 3);
    let p = cpu.registers().p;
    assert_eq!(p & (flag::N | flag::V | flag::Z), flag::Z);
}

/// RMB and SMB clear and set one bit of a zero page byte, and BBR and BBS
/// branch on one.
///
/// The datasheet, table 6-4.
#[test]
fn the_bit_instructions_work_on_one_bit_of_the_zero_page() {
    let mut board = Board::new(w65c02_asm!(
        "
            smb3 $10
            rmb0 $10
            bbs3 $10, set
            stp
        set:
            bbr0 $10, clear
            stp
        clear:
            nop
        "
    ));
    board.memory[0x10] = 0x01;
    let mut cpu = ready();
    assert_eq!(steps(&mut cpu, &mut board, 4), [5, 5, 6, 6]);
    assert_eq!(board.memory[0x10], 0x08);
    assert_eq!(cpu.registers().pc, 0x800C);
}

/// TSB and TRB set Z from A and the operand, and set or clear A's bits in it.
///
/// The datasheet, table 6-4.
#[test]
fn tsb_and_trb_test_and_change_bits() {
    let mut board = Board::new(w65c02_asm!("lda #$0F\n tsb $10\n trb $11"));
    board.memory[0x10] = 0xF0;
    board.memory[0x11] = 0xFF;
    let mut cpu = ready();
    steps(&mut cpu, &mut board, 3);
    assert_eq!(board.memory[0x10..0x12], [0xFF, 0xF0]);
    assert_eq!(cpu.registers().p & flag::Z, 0);
}

/// The 44 reserved opcodes run as NOPs of their lengths and cycles.
///
/// The datasheet counts 212 opcodes, section 1.1, and gives the other 44 their
/// lengths and cycles in table 7-1.
#[test]
fn the_reserved_opcodes_are_nops_of_their_length_and_cycles() {
    let mut reserved = Vec::new();
    for opcode in 0..=255u8 {
        let mut board = Board::new(w65c02_asm!("nop"));
        board.memory[0x8000] = opcode;
        let mut cpu = ready();
        if let Ok(Step::Reserved { opcode: seen, pc, cycles }) = cpu.step(&mut board) {
            assert_eq!((seen, pc), (opcode, 0x8000));
            let length = cpu.registers().pc - 0x8000;
            reserved.push((opcode, length, cycles));
        }
    }
    assert_eq!(reserved.len(), 256 - 212);
    let expect = |opcode: u8| match opcode {
        0x02 | 0x22 | 0x42 | 0x62 | 0x82 | 0xC2 | 0xE2 => (2, 2),
        0x44 => (2, 3),
        0x54 | 0xD4 | 0xF4 => (2, 4),
        0x5C => (3, 8),
        0xDC | 0xFC => (3, 4),
        _ => (1, 1),
    };
    for (opcode, length, cycles) in reserved {
        assert_eq!((length, cycles), expect(opcode), "{opcode:02X}");
    }
}

/// 5C is three bytes and eight cycles.
///
/// Not settled: the datasheet's table 7-1 gives 5C eight cycles.
/// SingleStepTests' wdc65c02 set has four. This follows the datasheet.
/// Unconfirmed on hardware.
#[test]
fn reserved_5c_takes_eight_cycles() {
    let mut board = Board::new(w65c02_asm!(".byte $5C, $34, $12"));
    let mut cpu = ready();
    assert!(matches!(cpu.step(&mut board), Ok(Step::Reserved { cycles: 8, .. })));
}

// ---- waiting for I/O ----

/// A bus cycle the bus leaves to the caller stops the step at that cycle,
/// and the step carries on with the answer, without doing the cycles
/// before it again.
#[test]
fn a_step_waits_for_io_and_carries_on_with_the_answer() {
    let mut board = Board::new(w65c02_asm!("lda #1\n inc $6000\n lda $6000"));
    board.io = Some(0x6000);
    let mut cpu = ready();
    step(&mut cpu, &mut board);
    let before = board.cycles.len();

    // INC reads, reads again and writes: each is left to the caller.
    let step = cpu.step(&mut board).unwrap();
    assert_eq!(step, Step::Waiting { cycle: 5, access: Access::Read(0x6000) });
    let step = cpu.resume(&mut board, Ok(0x41)).unwrap();
    assert_eq!(step, Step::Waiting { cycle: 6, access: Access::Read(0x6000) });
    let step = cpu.resume(&mut board, Ok(0x41)).unwrap();
    assert_eq!(step, Step::Waiting { cycle: 7, access: Access::Write(0x6000, 0x42) });
    assert_eq!(cpu.resume(&mut board, Ok(0)).unwrap(), Step::Ran(6));
    // The fetches of INC reached the bus once each.
    assert_eq!(board.cycles.len() - before, 3);

    let step = cpu.step(&mut board).unwrap();
    assert_eq!(step, Step::Waiting { cycle: 11, access: Access::Read(0x6000) });
    assert_eq!(cpu.resume(&mut board, Ok(0x80)).unwrap(), Step::Ran(4));
    assert_eq!(cpu.registers().a, 0x80);
    assert_eq!(cpu.registers().p & flag::N, flag::N);
}

/// A fault the caller answers a bus cycle with stops the step with that fault.
#[test]
fn a_fault_in_a_bus_cycle_left_to_the_caller_stops_the_step() {
    let mut board = Board::new(w65c02_asm!("lda $6000"));
    board.io = Some(0x6000);
    let mut cpu = ready();
    assert!(matches!(cpu.step(&mut board), Ok(Step::Waiting { .. })));
    let fault = ComponentFault::BadDataAddress { addr: 0x6000 };
    assert_eq!(cpu.resume(&mut board, Err(fault.clone())), Err(fault));
}
