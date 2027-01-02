//! Tests of the fetch unit, on a flash with wait states.
//!
//! 100166 0001-04 does not say when the core fetches. The cycles of the
//! programs are those of an STM32F411RET6 with its prefetch and caches off, at
//! 0 to 3 wait states, but where a test says otherwise.

use super::*;
use crate::Bus;
use crate::wait_states::{DataRead, WaitStates};

/// A flash like the STM32F411's without prefetch and caches: it reads rows of
/// 128 bits, and keeps the last for instructions and the last for data.
#[derive(Default)]
struct Rows {
    wait_states: i64,
    instructions: Option<(u32, i64)>,
    data: Option<u32>,
    free: i64,
    /// See [`WaitStates::keeps_address`].
    keeps: bool,
}

impl Rows {
    fn new(wait_states: i64) -> Self {
        Rows { wait_states, ..Rows::default() }
    }
}

impl WaitStates for Rows {
    fn control(&mut self, control: u32) {
        self.wait_states = i64::from(control);
    }

    fn fetch(&mut self, addr: u32, at: i64, earliest: i64) -> i64 {
        if self.wait_states == 0 {
            return at + 1;
        }
        if let Some((row, ready)) = self.instructions
            && row == addr >> 4
        {
            return ready.max(at + 1);
        }
        let from = if self.keeps { at } else { earliest };
        self.free = from.max(self.free) + 1 + self.wait_states;
        self.instructions = Some((addr >> 4, self.free));
        self.free
    }

    fn read(&mut self, addr: u32, at: i64) -> DataRead {
        if self.wait_states == 0 || self.data.replace(addr >> 4) == Some(addr >> 4) {
            return DataRead { arrives: at + 1, delays_fetch: 0 };
        }
        self.free = at.max(self.free) + 1 + self.wait_states;
        DataRead { arrives: self.free, delays_fetch: 0 }
    }

    fn keeps_address(&self) -> bool {
        self.keeps
    }

    fn misses(&self, addr: u32) -> bool {
        self.wait_states > 0 && self.instructions.is_none_or(|(row, _)| row != addr >> 4)
    }
}

/// NOP; NOP; ISB; LDR.W r10, [r12]; MOV r6, r6 before a program that starts at
/// [`BODY`], and MOV r6, r6; LDR.W r11, [r12] after it. The cycles are those
/// from one load to the other, less the 4 without a program.
const BEFORE: [u16; 11] =
    [0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xF3BF, 0x8F6F, 0xF8DC, 0xA000, 0x4636];
const AFTER: [u16; 3] = [0x4636, 0xF8DC, 0xB000];
const BODY: u32 = CODE + 2 * BEFORE.len() as u32;

/// The cycles of the program `body` at 0, 1, 2 and 3 wait states, after
/// `setup`.
fn measure(body: &[u16], setup: impl Fn(&mut M4)) -> [u32; 4] {
    measure_on(false, body, setup)
}

/// The same, on a flash that keeps an address if `keeps`.
fn measure_on(keeps: bool, body: &[u16], setup: impl Fn(&mut M4)) -> [u32; 4] {
    let program = [&BEFORE[..], body, &AFTER].concat();
    [0, 1, 2, 3].map(|wait_states| {
        let all = cycles(&program, |m| {
            m.mem.wait_states(Rows { keeps, ..Rows::new(wait_states) });
            m.cpu.r[12] = SHCSR;
            setup(m);
        });
        // From the end of the first load, the eighth instruction.
        all[8..].iter().sum::<u32>() - 4
    })
}

/// The rows come one by one. A row has 8 instructions of 16 bits, which hide
/// the wait states, but only 4 of 32 bits, which do not.
#[test]
fn code_waits_for_its_rows() {
    // MOV r5, r6 and MOVW r5, #1.
    assert_eq!(measure(&[0x4635; 64], |_| {}), [64, 64, 64, 65]);
    assert_eq!(measure(&[0xF240, 0x0501].repeat(32), |_| {}), [32, 39, 48, 57]);
}

/// A loop waits for its first row each time round.
#[test]
fn a_loop_waits_for_its_target() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "1: subs r5, #1\n bne 1b"));
    assert_eq!(measure(&code, |m| m.cpu.r[5] = 32), [95, 188, 250, 313]);
}

/// Branches of every kind wait for the words they go to.
#[test]
fn branches_wait_for_their_targets() {
    let call = code(thumb_asm!(cpu = "cortex-m4", "bl 1f\n b 2f\n 1: bx lr\n 2:"));
    let zero = code(thumb_asm!(cpu = "cortex-m4", "cbz r5, 1f\n nop\n 1:"));
    let not_zero = code(thumb_asm!(cpu = "cortex-m4", "cbnz r5, 1f\n nop\n 1:"));
    let register = code(thumb_asm!(cpu = "cortex-m4", "bx r5\n nop\n 1:"));
    let table = code(thumb_asm!(cpu = "cortex-m4", "tbb [pc, r5]\n .byte 1, 1\n 1:"));
    let load = code(thumb_asm!(cpu = "cortex-m4", "ldr pc, [r0]\n nop\n nop\n 1:"));
    let pop = code(thumb_asm!(cpu = "cortex-m4", "pop {pc}\n nop\n 1:"));
    let isb = code(thumb_asm!(cpu = "cortex-m4", "isb"));
    assert_eq!(measure(&call, |_| {}), [6, 6, 7, 8]);
    assert_eq!(measure(&zero, |_| {}), [3, 3, 3, 3]);
    assert_eq!(measure(&not_zero, |_| {}), [2, 2, 2, 3]);
    assert_eq!(measure(&register, |m| m.cpu.r[5] = (BODY + 4) | 1), [3, 3, 3, 3]);
    assert_eq!(measure(&table, |_| {}), [6, 7, 9, 11]);
    let target = |after: u32| {
        move |m: &mut M4| {
            m.cpu.r[0] = STACK_TOP - 4;
            m.cpu.set_sp(STACK_TOP - 4);
            m.mem.write(STACK_TOP - 4, Size::Word, (BODY + after) | 1, &crate::all, 0).unwrap();
        }
    };
    assert_eq!(measure(&load, target(8)), [5, 5, 6, 7]);
    assert_eq!(measure(&pop, target(4)), [5, 5, 5, 5]);
    assert_eq!(measure(&isb, |_| {}), [3, 3, 4, 5]);
}

/// A flash that keeps an address reads the next row before a branch's target,
/// and the target of a branch that is not taken.
///
/// These cycles are the model's. The rules come from an nRF52840-QIAA-D, whose
/// cycles the tests of `microsim-nrf` have.
#[test]
fn an_address_that_is_kept_delays_branches() {
    let taken = code(thumb_asm!(
        cpu = "cortex-m4",
        ".rept 7\n nop\n .endr\n b 1f\n .rept 20\n nop\n .endr\n 1:"
    ));
    let untaken = code(thumb_asm!(
        cpu = "cortex-m4",
        "cmp r5, r5\n bne 1f\n .rept 4\n movw r5, #1\n .endr\n .rept 8\n nop\n .endr\n 1:"
    ));
    assert_eq!(measure_on(false, &taken, |_| {}), [9, 10, 11, 14]);
    assert_eq!(measure_on(true, &taken, |_| {}), [9, 10, 12, 15]);
    assert_eq!(measure_on(false, &untaken, |_| {}), [14, 16, 18, 20]);
    assert_eq!(measure_on(true, &untaken, |_| {}), [14, 17, 21, 25]);
}

/// IT folds onto the instruction before it only if it has come in time.
#[test]
fn it_does_not_fold_if_it_comes_late() {
    let it = code(thumb_asm!(cpu = "cortex-m4", "mov r5, r6\n it ne\n movne r5, r6"));
    assert_eq!(measure(&it, |_| {}), [2, 2, 3, 4]);
}

/// A load of data from the flash waits for its row, and one from the row that
/// was read last does not.
#[test]
fn loads_wait_for_their_rows() {
    let one = code(thumb_asm!(cpu = "cortex-m4", "ldr r5, [r4]"));
    let row = code(thumb_asm!(
        cpu = "cortex-m4",
        "ldr r5, [r4]\n ldr r5, [r4, #4]\n ldr r5, [r4, #8]\n ldr r5, [r4, #12]"
    ));
    let rows = code(thumb_asm!(
        cpu = "cortex-m4",
        "ldr r5, [r4]\n ldr r5, [r4, #16]\n ldr r5, [r4, #32]\n ldr r5, [r4, #48]"
    ));
    let data = |m: &mut M4| m.cpu.r[4] = FLASH_BASE + 0x400;
    assert_eq!(measure(&one, data), [2, 3, 4, 5]);
    assert_eq!(measure(&row, data), [5, 6, 7, 9]);
    assert_eq!(measure(&rows, data), [5, 9, 13, 18]);
}

/// Code in the RAM does not wait for its fetches, but for the data it reads
/// from the flash. Once it branches to the flash, it waits there.
///
/// This is not measured. It follows from the rules.
#[test]
fn code_in_ram_waits_for_data_in_flash_only() {
    // LDM r4, {r0-r3}; MOVW r5, #1; BX r6.
    let program = [0xE894u16, 0x000F, 0xF240, 0x0501, 0x4730];
    let mut m = machine(&[0xBF00, 0xBF00]);
    m.mem.wait_states(Rows::new(3));
    for (addr, &half) in (RAM_BASE..).step_by(2).zip(&program) {
        m.mem.write(addr, Size::Half, u32::from(half), &crate::all, 0).unwrap();
    }
    m.cpu.pc = RAM_BASE;
    m.cpu.r[4] = FLASH_BASE + 0x108;
    m.cpu.r[6] = CODE | 1;
    // Two rows, of 3 wait states each.
    assert_eq!(m.step().unwrap(), 5 + 6);
    assert_eq!(m.step().unwrap(), 1);
    assert_eq!(m.step().unwrap(), 3);
    assert_eq!((m.cpu.pc, m.step().unwrap()), (CODE, 1 + 3));
}

/// An instruction that branches to itself takes as long each time after the
/// first few, also after the core skipped some of them.
///
/// This is not measured. It is what lets the core skip.
#[test]
fn skipping_a_loop_does_not_change_its_cycles() {
    let mut m = machine(&[]);
    m.mem.wait_states(Rows::new(3));
    m.step().unwrap();
    assert!(!m.cpu.is_steady());
    for _ in 0..4 {
        m.step().unwrap();
    }
    assert!(m.cpu.is_steady());
    let length = m.step().unwrap();
    m.cpu.skip_until(m.cycles() + 1000 * u64::from(length));
    assert_eq!([(); 3].map(|()| m.step().unwrap()), [length; 3]);
}

/// The first instruction of a handler has come within the cycles of the
/// exception's entry, if the flash has no wait states.
///
/// 100166 0001-04 section 3.9.2. What wait states add is not measured.
#[test]
fn an_exception_entry_includes_the_first_fetches() {
    let program = code(thumb_asm!(cpu = "cortex-m4", "str r1, [r0]\n nop\n movw r2, #1\n nop"));
    let run = |waits: bool| {
        let mut m = machine(&program);
        if waits {
            m.mem.wait_states(Rows::new(0));
        }
        // ICSR.PENDSVSET, and a vector table in the RAM.
        (m.cpu.r[0], m.cpu.r[1]) = (0xE000_ED04, 1 << 28);
        m.cpu.scs.vtor = RAM_BASE;
        m.mem.write(RAM_BASE + 14 * 4, Size::Word, (CODE + 4) | 1, &crate::all, 0).unwrap();
        let cycles = [(); 4].map(|()| m.step().unwrap());
        assert_eq!(m.cpu.ipsr, 14);
        cycles
    };
    assert_eq!(run(true), run(false));
}
