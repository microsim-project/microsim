//! Unit tests of the coprocessor interface: what the core asks of a coprocessor
//! that the chip adds, who may use it, and what its answers do.
//!
//! Section numbers are those of DDI 0553B.z, and with 100230 those of 100230
//! 0004-00.

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;

use super::exceptions::*;
use super::security::{SECURE, config, peek_ns, poke_ns};
use super::states::sau_region;
use super::*;
use crate::Rights;
use crate::nvic::exception::*;
use crate::v8m::{Context, Coprocessor, Instruction, Operation, Outcome, Port, Security};

const NSACR: u32 = 0xE000_ED8C;
const SAU_CTRL: u32 = 0xE000_EDD0;
const UNDEFINSTR: u32 = 1 << 16;
const NOCP: u32 = 1 << 19;
/// Full access to CP0 and CP1.
const BOTH: u32 = 0b1111;

const ABSENT: &str = "an instruction for a coprocessor the core does not have";

thread_local! {
    /// What the coprocessor was asked, and who asked.
    static ASKED: RefCell<Vec<(Instruction, Context)>> = const { RefCell::new(Vec::new()) };
    /// What it answers, in turn. After that, it is done and gives zeros.
    static ANSWERS: RefCell<VecDeque<Outcome>> = const { RefCell::new(VecDeque::new()) };
    /// How many instructions were abandoned, and whether it requests the NMI
    /// then.
    static ABANDONED: Cell<u32> = const { Cell::new(0) };
    static ALARMED: Cell<bool> = const { Cell::new(false) };
    /// How many coprocessors were reset.
    static RESET: Cell<u32> = const { Cell::new(0) };
}

/// A coprocessor that answers as the test has it. Each test has a thread of its
/// own.
#[derive(Debug)]
struct Scripted;

impl Coprocessor for Scripted {
    fn reset(&mut self) {
        RESET.set(RESET.get() + 1);
        ABANDONED.set(0);
    }

    fn execute(
        &mut self,
        instruction: Instruction,
        context: Context,
    ) -> Result<Outcome, ComponentFault> {
        ASKED.with_borrow_mut(|asked| asked.push((instruction, context)));
        let answer = ANSWERS.with_borrow_mut(VecDeque::pop_front);
        Ok(answer.unwrap_or(Outcome::Done([0; 2])))
    }

    fn abandoned(&mut self) {
        ABANDONED.set(ABANDONED.get() + 1);
    }

    fn nmi(&self) -> bool {
        ALARMED.get() && ABANDONED.get() != 0
    }
}

/// CP0 for both Security states, and CP1 for the Secure one alone.
fn ports() -> Vec<Port> {
    let port = |number, secure_only| Port { number, secure_only, coprocessor: Box::new(Scripted) };
    vec![port(0, false), port(1, true)]
}

fn answers(outcomes: impl IntoIterator<Item = Outcome>) {
    ANSWERS.set(outcomes.into_iter().collect());
}

fn asked() -> Vec<Instruction> {
    ASKED.with_borrow(|asked| asked.iter().map(|(instruction, _)| *instruction).collect())
}

/// Run `code` after `setup`, with full access to the coprocessors, on a core
/// that stops on a HardFault.
fn run_with(code: &[u16], setup: impl FnOnce(&mut M33)) -> Result<M33, ComponentFault> {
    let mut m = machine_with(Config { coprocessors: ports, ..stopping() }, code);
    cpacr_set(&mut m, BOTH);
    setup(&mut m);
    finish(m, code)
}

fn why(code: &[u16]) -> String {
    match run_with(code, |_| {}).err() {
        Some(ComponentFault::HardFault { pc: CODE, why }) => why.into(),
        Some(ComponentFault::Unpredictable { pc: CODE, what }) => format!("UNPREDICTABLE: {what}"),
        other => panic!("{other:?}"),
    }
}

/// A core that takes its exceptions, with `main` and the code of `own`.
fn taking(security: Security, main: &[u16], own: &[(u32, &[u16])]) -> M33 {
    let config = Config { coprocessors: ports, ..config(security) };
    let mut m = machine_with_handlers_and(config, main, own);
    poke(&mut m, CPACR, BOTH).unwrap();
    m
}

fn mrc() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", "mrc p0, #0, r0, c0, c0, #0"))
}

// ---- what the coprocessor is asked ----

/// Sections C2.4.32, C2.4.115, C2.4.116, C2.4.123 and C2.4.124: the fields of
/// each instruction, and what T2 encodes, the variants with a 2.
#[test]
fn a_coprocessor_gets_the_fields_of_each_instruction() {
    let elfs: [&[u8]; 2] = [
        thumb_asm!(
            cpu = "cortex-m33",
            "cdp p0, #9, c1, c2, c3, #4\n mcr p0, #5, r1, c6, c7, #3\n \
             mcrr p0, #10, r1, r2, c11\n mrc p0, #6, r3, c12, c13, #2\n \
             mrrc p0, #11, r4, r5, c14"
        ),
        thumb_asm!(
            cpu = "cortex-m33",
            "cdp2 p0, #9, c1, c2, c3, #4\n mcr2 p0, #5, r1, c6, c7, #3\n \
             mcrr2 p0, #10, r1, r2, c11\n mrc2 p0, #6, r3, c12, c13, #2\n \
             mrrc2 p0, #11, r4, r5, c14"
        ),
    ];
    for (elf, second) in elfs.into_iter().zip([false, true]) {
        ASKED.take();
        run_with(&code(elf), |m| (m.cpu.r[1], m.cpu.r[2]) = (111, 222)).unwrap();
        let operations = [
            Operation::Cdp { opc1: 9, crd: 1, crn: 2, crm: 3, opc2: 4 },
            Operation::Mcr { opc1: 5, crn: 6, crm: 7, opc2: 3, value: 111 },
            Operation::Mcrr { opc1: 10, crm: 11, values: [111, 222] },
            Operation::Mrc { opc1: 6, crn: 12, crm: 13, opc2: 2, flags: false },
            Operation::Mrrc { opc1: 11, crm: 14 },
        ];
        assert_eq!(asked(), operations.map(|operation| Instruction { second, operation }));
    }
}

/// The coprocessor knows who asks, when and from where.
#[test]
fn a_coprocessor_is_told_the_rights_and_the_cycle() {
    let main = code(thumb_asm!(
        cpu = "cortex-m33",
        "mrc p0, #0, r0, c0, c0, #0\n msr control, r1\n mrc p0, #0, r0, c0, c0, #0"
    ));
    for (security, secure) in [(Security::Absent, false), (SECURE, true)] {
        ASKED.take();
        let mut m = taking(security, &main, &[]);
        m.cpu.r[1] = 1;
        run_to(&mut m, MAIN + 12);
        let context =
            |privileged, now, pc| Context { rights: Rights { secure, privileged }, now, pc };
        let asked: Vec<_> = ASKED.take().into_iter().map(|(_, context)| context).collect();
        assert_eq!(asked, [context(true, 0, MAIN), context(false, 2, MAIN + 8)]);
    }
}

// ---- what comes of its answer ----

/// Section C2.4.124: MRRC puts the first word in Rt and the second in Rt2, and
/// section C2.4.123: MRC the one it gets in Rt. An instruction takes one cycle:
/// "low-latency data transfer" (100230 section B6.1), and the RP2350's
/// datasheet has "the one-cycle base cost of executing a coprocessor
/// instruction".
#[test]
fn the_registers_take_what_a_coprocessor_gives() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "mrrc p0, #0, r0, r1, c0\n mrc p0, #0, lr, c0, c0, #0"
    ));
    answers([Outcome::Done([1, 2]), Outcome::Done([3, 4])]);
    let m = run_with(&code, |_| {}).unwrap();
    assert_eq!((m.cpu.r[0], m.cpu.r[1], m.cpu.lr), (1, 2, 3));
    assert_eq!(m.cycles(), 2);
}

/// Section C2.4.123: with Rt of 15, "bits \[31:28\] of the transferred value
/// are written to the APSR condition flags".
#[test]
fn mrc_to_the_flags_writes_n_z_c_and_v() {
    let code = code(thumb_asm!(cpu = "cortex-m33", "mrc p0, #0, apsr_nzcv, c0, c0, #0"));
    answers([Outcome::Done([0xAFFF_FFFF, 0])]);
    let m = run_with(&code, |m| m.cpu.apsr = 0x5801_0000).unwrap();
    assert_eq!(m.cpu.apsr, 0xA801_0000);
    let operation = Operation::Mrc { opc1: 0, crn: 0, crm: 0, opc2: 0, flags: true };
    assert_eq!(asked(), [Instruction { second: false, operation }]);
}

/// Section C2.4.123: "If no coprocessor can execute the instruction, a
/// UsageFault exception is generated". With the coprocessor there it is
/// UNDEFINSTR, as 100230 section B6.3 has it for LDC.
#[test]
fn an_instruction_that_the_coprocessor_does_not_have_is_undefined() {
    let mut m = taking(Security::Absent, &mrc(), &[]);
    poke(&mut m, SHCSR, USGFAULTENA).unwrap();
    answers([Outcome::Undefined]);
    run_to(&mut m, handler(USAGE_FAULT));
    assert_eq!((peek(&mut m, CFSR), stacked(&m, 6)), (UNDEFINSTR, MAIN));
}

/// 100230 section B6.3: "The LDC(2) or STC(2) instructions are not supported",
/// and take "an Undefined instruction (UNDEFINSTR) UsageFault" if the
/// coprocessor is there.
#[test]
fn ldc_and_stc_are_undefined() {
    let ldc = code(thumb_asm!(cpu = "cortex-m33", "ldc p0, c0, [r1]"));
    let stc = code(thumb_asm!(cpu = "cortex-m33", "stc2 p0, c0, [r1]"));
    for code in [ldc, stc] {
        assert_eq!(why(&code), "an undefined instruction");
    }
    assert!(asked().is_empty());
}

/// The registers that sections C2.4.115, C2.4.116, C2.4.123 and C2.4.124 do not
/// permit.
#[test]
fn moves_with_sp_or_pc_are_unpredictable() {
    let single = "UNPREDICTABLE: MCR or MRC with SP";
    let double = "UNPREDICTABLE: MCRR or MRRC with SP or PC";
    for (code, what) in [
        // MCR p0, #0, SP, c0, c0, #0, and MRC.
        ([0xEE00, 0xD010], single),
        ([0xEE10, 0xD010], single),
        ([0xEE00, 0xF010], "UNPREDICTABLE: MCR with PC"),
        // MCRR p0, #0, SP, R0, c0 and so on, and MRRC.
        ([0xEC40, 0xD000], double),
        ([0xEC4D, 0x0000], double),
        ([0xEC40, 0xF000], double),
        ([0xEC4F, 0x0000], double),
        ([0xEC5F, 0x0000], double),
        ([0xEC51, 0x1000], "UNPREDICTABLE: MRRC with the same register twice"),
    ] {
        assert_eq!(why(&code), what, "{code:x?}");
    }
}

/// An instruction of a coprocessor in an IT block runs under its condition, and
/// the block moves on.
#[test]
fn a_coprocessor_instruction_runs_in_an_it_block() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "ite eq\n mrceq p0, #0, r0, c0, c0, #0\n mrcne p0, #1, r1, c0, c0, #0\n movs r2, #9"
    ));
    for (apsr, r) in [(0x4000_0000, [7, 0, 9]), (0, [0, 7, 9])] {
        for answer in [Outcome::Done([7, 0]), Outcome::Load([RAM_BASE, 0])] {
            answers([answer]);
            let setup = |m: &mut M33| {
                m.cpu.apsr = apsr;
                ram_set(m, 7);
            };
            assert_eq!(run_with(&code, setup).unwrap().cpu.r[..3], r);
        }
    }
}

// ---- accesses of its own ----

/// A coprocessor that is a way to the chip's bus loads and stores whole words,
/// in the cycle of the instruction.
#[test]
fn a_coprocessor_accesses_the_bus_in_the_cycle_of_its_instruction() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "mcrr p0, #0, r0, r1, c0\n mrrc p0, #0, r2, r3, c0\n mrc p0, #0, r4, c0, c0, #0"
    ));
    answers([
        Outcome::Store([Some((RAM_BASE, 11)), Some((RAM_BASE + 8, 22))]),
        Outcome::Load([RAM_BASE + 8, RAM_BASE]),
        Outcome::Load([RAM_BASE, 1]),
    ]);
    let m = run_with(&code, |_| {}).unwrap();
    assert_eq!(m.cpu.r[2..5], [22, 11, 11]);
    assert_eq!(m.cycles(), 3);
}

/// What is nowhere on the bus faults, as for any access.
#[test]
fn an_access_of_a_coprocessor_to_nothing_faults() {
    answers([Outcome::Load([0x6000_0000, 0])]);
    let fault = run_with(&mrc(), |_| {}).err();
    assert_eq!(fault, Some(ComponentFault::BadDataAddress { addr: 0x6000_0000 }));
}

// ---- stalls ----

/// The RP2350's datasheet, section 3.6.3.6: a coprocessor can stall "the
/// coprocessor opcode interface during the opcode phase". The instruction runs
/// again after the stall, once.
#[test]
fn a_stalled_instruction_completes_when_the_coprocessor_lets_it() {
    let code = [mrc(), code(thumb_asm!(cpu = "cortex-m33", "movs r1, #1"))].concat();
    answers([Outcome::Stall(Some(40)), Outcome::Done([5, 0])]);
    let mut m = machine_with(Config { coprocessors: ports, ..stopping() }, &code);
    cpacr_set(&mut m, BOTH);
    assert_eq!(m.step(), Ok(0));
    assert!(m.cpu.sleeping());
    assert_eq!((m.cpu.pc, m.cpu.next_event()), (CODE, Some(40)));
    assert_eq!(m.run(10), Ok(Stop::Halted));
    assert_eq!((m.cpu.r[0], m.cpu.r[1]), (5, 1));
    let cycles: Vec<_> = ASKED.take().iter().map(|(_, context)| context.now).collect();
    assert_eq!(cycles, [0, 40]);
    assert_eq!(ABANDONED.get(), 0);
}

/// Nothing but an exception ends a stall without an end.
#[test]
fn a_stall_for_ever_leaves_the_core_asleep() {
    answers([Outcome::Stall(None)]);
    let mut m = taking(Security::Absent, &mrc(), &[]);
    assert_eq!(m.run(10), Ok(Stop::Asleep));
    m.cpu.event_receive();
    assert_eq!((m.step(), m.cpu.pc), (Ok(0), MAIN));
}

/// The RP2350's datasheet, section 3.6.3.6: "The Cortex-M33 may choose to
/// abandon a stalled coprocessor instruction due to an interrupt", and it is
/// issued again after the handler. One that PRIMASK masks is not taken, and so
/// ends nothing.
#[test]
fn an_exception_abandons_a_stalled_instruction() {
    let mut m = taking(Security::Absent, &mrc(), &[(PENDSV, &bx_lr())]);
    answers([Outcome::Stall(None), Outcome::Done([5, 0])]);
    m.cpu.primask = true;
    m.step().unwrap();
    poke(&mut m, ICSR, 1 << 28).unwrap();
    assert_eq!((m.step(), ABANDONED.get()), (Ok(0), 0));
    m.cpu.primask = false;
    run_to(&mut m, OWN_HANDLERS);
    assert_eq!((stacked(&m, 6), ABANDONED.get(), asked().len()), (MAIN, 1, 1));
    run_to(&mut m, MAIN + 4);
    assert_eq!((m.cpu.r[0], asked().len()), (5, 2));
}

/// A stall is no sleep: SCR.SLEEPDEEP does not matter to it. Without a model of
/// deep sleep, WFI would fault.
#[test]
fn a_stall_is_not_deep_sleep() {
    let mut m = taking(Security::Absent, &mrc(), &[]);
    poke(&mut m, 0xE000_ED10, 1 << 2).unwrap();
    answers([Outcome::Stall(None)]);
    assert_eq!(m.run(10), Ok(Stop::Asleep));
}

/// The RP2350's datasheet, section 3.6.3.7.7: its RCP answers an abandoned
/// instruction "by asserting the non-maskable interrupt, pre-empting the
/// interrupt handler". The request stays, so that the NMI is taken again after
/// its handler.
#[test]
fn a_coprocessor_requests_the_nmi_until_reset() {
    ALARMED.set(true);
    let main = [mrc(), code(thumb_asm!(cpu = "cortex-m33", "b ."))].concat();
    let mut m = taking(Security::Absent, &main, &[(NMI, &bx_lr())]);
    answers([Outcome::Stall(None)]);
    m.step().unwrap();
    poke(&mut m, ICSR, 1 << 28).unwrap();
    for _ in 0..2 {
        run_to(&mut m, OWN_HANDLERS);
        assert_eq!(m.cpu.ipsr, NMI);
        // The chip sets its lines at each step, which the request outlives.
        m.cpu.irq_lines_set(&[0; 4]);
        m.step().unwrap();
    }
    ABANDONED.set(0);
    m.reset().unwrap();
    poke(&mut m, CPACR, BOTH).unwrap();
    m.cpu.irq_lines_set(&[0; 4]);
    m.step().unwrap();
    assert_eq!(m.cpu.ipsr, 0);
}

// ---- who may use it ----

/// Section D1.2.14: the fields of the coprocessors that are there keep what is
/// written, and the others are RAZ/WI. 100230 section B6.5: of one that only
/// Secure software can have, so is the Non-secure state's.
#[test]
fn cpacr_has_the_fields_of_the_coprocessors() {
    for (security, kept) in
        [(Security::Absent, 0xF0_000F), (Security::NonSecure, 0xF0_0003), (SECURE, 0xF0_000F)]
    {
        let mut m = taking(security, &[], &[]);
        poke(&mut m, CPACR, u32::MAX).unwrap();
        assert_eq!(peek(&mut m, CPACR), kept);
    }
    let mut m = taking(SECURE, &[], &[]);
    poke_ns(&mut m, CPACR, u32::MAX);
    assert_eq!((peek_ns(&mut m, CPACR), peek(&mut m, CPACR)), (0xF0_0003, BOTH));
    let config = Config { coprocessors: ports, fpu: false, ..stopping() };
    let mut m = machine_with(config, &[]);
    poke(&mut m, CPACR, u32::MAX).unwrap();
    assert_eq!(peek(&mut m, CPACR), BOTH);
}

/// Section D1.2.181 and 100230 section B6.5: NSACR has the bits of the
/// coprocessors that Non-secure software can have.
#[test]
fn nsacr_has_the_bits_of_the_coprocessors_of_both_states() {
    let mut m = taking(SECURE, &[], &[]);
    poke(&mut m, NSACR, 0xCFF).unwrap();
    assert_eq!(peek(&mut m, NSACR), 0xC01);
}

/// Section D1.2.14: 0b00 denies access, and 0b01 denies it to unprivileged
/// code, with a NOCP UsageFault. 0b10 is reserved.
#[test]
fn cpacr_decides_who_may_use_a_coprocessor() {
    let denied = "a coprocessor instruction while CPACR denies access";
    for (field, npriv, permitted) in [
        (0b00, false, Err(denied)),
        (0b01, false, Ok(())),
        (0b01, true, Err(denied)),
        (0b11, true, Ok(())),
    ] {
        let result = run_with(&mrc(), |m| {
            cpacr_set(m, field);
            m.cpu.npriv = npriv;
        });
        let hard_fault = |why| ComponentFault::HardFault { pc: CODE, why };
        assert_eq!(result.map(|_| ()), permitted.map_err(hard_fault), "{field:#b} {npriv}");
    }
    let what = "a coprocessor instruction with CPACR reserved";
    let fault = run_with(&mrc(), |m| cpacr_set(m, 0b10)).err();
    assert_eq!(fault, Some(ComponentFault::Unpredictable { pc: CODE, what }));
}

/// 100230 section B6.3: one that is "either not present or disabled" takes "a
/// No coprocessor (NOCP) UsageFault", before its registers are looked at.
#[test]
fn a_coprocessor_that_is_not_there_raises_nocp() {
    let absent = code(thumb_asm!(cpu = "cortex-m33", "mrc p2, #0, r0, c0, c0, #0"));
    assert_eq!(why(&absent), ABSENT);
    assert_eq!(why(&code(thumb_asm!(cpu = "cortex-m33", "ldc p2, c0, [r1]"))), ABSENT);
    // MCR p2, #0, SP, c0, c0, #0.
    assert_eq!(why(&[0xEE00, 0xD210]), ABSENT);
    let mut m = taking(Security::Absent, &absent, &[]);
    poke(&mut m, SHCSR, USGFAULTENA).unwrap();
    run_to(&mut m, handler(USAGE_FAULT));
    assert_eq!(peek(&mut m, CFSR), NOCP);
}

/// Section E2.1.242: Non-secure code needs NSACR's permission too, without
/// which the UsageFault is the Secure state's. A coprocessor for the Secure
/// state alone raises the Non-secure state's, as CPACR_NS denies it.
#[test]
fn nsacr_decides_whether_non_secure_code_may_use_a_coprocessor() {
    let cp1 = code(thumb_asm!(cpu = "cortex-m33", "mrc p1, #0, r0, c0, c0, #0"));
    for (code, nsacr, secure_fault, asked_times) in
        [(&mrc(), 0, Some(true), 0), (&mrc(), 1, None, 1), (&cp1, 3, Some(false), 0)]
    {
        ASKED.take();
        let mut m = taking(SECURE, code, &[]);
        poke(&mut m, NSACR, nsacr).unwrap();
        poke(&mut m, SHCSR, USGFAULTENA).unwrap();
        poke_ns(&mut m, SHCSR, USGFAULTENA);
        poke_ns(&mut m, CPACR, BOTH);
        // The flash and the RAM are Non-secure.
        sau_region(&mut m, 0, 0, RAM_BASE + RAM_SIZE - 1, 1);
        poke(&mut m, SAU_CTRL, 1).unwrap();
        m.cpu.security_state_change();
        m.cpu.msp = STACK_TOP;
        m.step().unwrap();
        if !m.cpu.is_secure() {
            m.cpu.security_state_change();
        }
        let found = [(peek(&mut m, CFSR), true), (peek_ns(&mut m, CFSR), false)];
        let found = found.into_iter().find(|(cfsr, _)| *cfsr != 0);
        assert_eq!(found, secure_fault.map(|secure| (NOCP, secure)));
        assert_eq!(ASKED.take().len(), asked_times);
    }
}

// ---- a chip's choice ----

/// A reset of the core resets its coprocessors, which ends their request of the
/// NMI.
#[test]
fn a_reset_resets_the_coprocessors_that_the_chip_gave() {
    let config = Config { coprocessors: Vec::new, ..stopping() };
    let mut m = machine_with(config, &[0xEE00, 0x0000]);
    m.cpu = Cpu::with_coprocessors(config, ports());
    m.reset().unwrap();
    assert_eq!(RESET.get(), 2);
    poke(&mut m, CPACR, BOTH).unwrap();
    m.step().unwrap();
    assert_eq!(asked().len(), 1, "they are still there");
}

/// A coprocessor has one of eight numbers of its own.
#[test]
#[should_panic(expected = "two coprocessors are CP0")]
fn two_coprocessors_with_the_same_number_are_refused() {
    let twice = || ports().into_iter().chain(ports()).collect();
    Cpu::new(Config { coprocessors: twice, ..stopping() });
}
