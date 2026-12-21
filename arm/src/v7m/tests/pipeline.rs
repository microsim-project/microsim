//! Unit tests of how neighbouring loads and stores change each other's
//! cycles: 100166 0001-04 section 3.3.3.

use super::*;

/// Registers pointing at RAM, apart from r5 and the offsets in r2 and r5.
fn pointers(m: &mut M4) {
    for r in [1, 3, 4, 6] {
        m.cpu.r[r] = RAM_BASE + 0x40 * r as u32;
    }
    m.cpu.r[2] = 8;
    m.cpu.r[5] = 4;
}

/// A load or store after a load takes a cycle less, if its address does
/// not use what the load wrote: the section's four examples take three,
/// three, three and four cycles.
///
/// 100166 0001-04 section 3.3.3.
#[test]
fn a_load_or_store_after_a_load_takes_a_cycle_less() {
    // Where r2 is a pointer rather than an offset.
    let pointer = RAM_BASE + 0x80;
    let examples = [
        (code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]\n ldr r1, [r2]")), pointer),
        (code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1, r2]\n str r0, [r3, #20]")), 8),
        (code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1, r2]\n str r1, [r3, r2]")), 8),
        (
            code(thumb_asm!(
                cpu = "cortex-m4",
                "ldr r0, [r1, r5]\n ldr r1, [r2]\n ldr r2, [r3, #4]"
            )),
            pointer,
        ),
    ];
    let totals: Vec<u32> = examples
        .iter()
        .map(|(code, r2)| {
            let setup = |m: &mut M4| {
                pointers(m);
                m.cpu.r[2] = *r2;
            };
            cycles(code, setup).iter().sum()
        })
        .collect();
    assert_eq!(totals, [3, 3, 3, 4]);
}

/// A load whose address uses the register the load before it wrote does
/// not pipeline, and takes its own 2 cycles.
///
/// 100166 0001-04 section 3.3.3.
#[test]
fn a_load_through_the_last_loads_result_does_not_pipeline() {
    let code =
        code(thumb_asm!(cpu = "cortex-m4", "str r1, [r1]\n nop\n ldr r0, [r1]\n ldr r2, [r0]"));
    assert_eq!(cycles(&code, pointers), [1, 1, 2, 2]);
}

/// Nothing pipelines after a store, and a store pipelines only after a
/// load.
///
/// 100166 0001-04 section 3.3.3: "STR can only be pipelined when it follows
/// an LDR, but nothing can be pipelined after the store."
#[test]
fn nothing_pipelines_after_a_store() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "ldr r0, [r1]\n str r0, [r3, r2]\n str r0, [r4, r2]\n ldr r0, [r1]"
    ));
    assert_eq!(cycles(&code, pointers), [2, 1, 2, 2]);
}

/// LDRD, STRD, LDM, STM, PUSH and POP do not pipeline with the
/// instructions around them, and nor does LDR into the PC.
///
/// 100166 0001-04 section 3.3.3: "LDRD and STRD cannot be pipelined with
/// preceding or following instructions", likewise "LDM and STM", and "LDR
/// PC,[any] is always a blocking operation".
#[test]
fn dual_and_multiple_accesses_do_not_pipeline() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        ldr r0, [r1]
        ldrd r6, r7, [r3]
        ldr r0, [r1]
        ldm r4, {r6, r7}
        ldr r0, [r1]
        push {r6}
        ldr r0, [r1]
        pop {r6}
        ldr r0, [r1]
        "
    ));
    assert_eq!(cycles(&code, pointers), [2, 3, 2, 3, 2, 2, 2, 2, 2]);
    let ldr_pc = super::code(thumb_asm!(
        cpu = "cortex-m4",
        "str r6, [r3]\n nop\n ldr r0, [r1]\n ldr.w pc, [r3]"
    ));
    let cycles = cycles(&ldr_pc, |m| {
        pointers(m);
        m.cpu.r[6] = end(&ldr_pc) | 1;
    });
    assert_eq!(cycles, [1, 1, 2, 5]);
}

/// LDREX and STREX pipeline as LDR does, after a load and before the next
/// load or store.
///
/// 100166 0001-04 section 3.3.3: "LDREX and STREX can be pipelined exactly
/// as LDR".
#[test]
fn exclusives_pipeline_as_loads() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "ldr r0, [r1]\n ldrex r2, [r3]\n strex r6, r0, [r3]\n ldr r0, [r1]"
    ));
    assert_eq!(cycles(&code, pointers), [2, 1, 1, 1]);
}

/// A load or store whose address uses a register that the instruction
/// before it computed waits a cycle for the register bank. One that uses
/// other registers does not.
///
/// 100166 0001-04 section 3.3.3: "There is no forwarding path for this
/// scenario."
#[test]
fn an_address_from_the_instruction_before_waits_a_cycle() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        adds r1, #4
        ldr r0, [r1]
        adds r2, #4
        ldr r0, [r1]
        movs r2, #4
        str r0, [r3, r2]
        sub sp, #8
        str r0, [sp]
        add r3, r3, r5
        str r0, [r3, #4]
        sub sp, #4
        push {r0}
        "
    ));
    assert_eq!(cycles(&code, pointers), [1, 3, 1, 2, 1, 3, 1, 2, 1, 2, 1, 3]);
}

/// A branch empties the pipeline: the target neither pipelines with a load
/// before the branch, nor waits for the link register BL wrote.
///
/// 100166 0001-04 table 3-1 and section 3.3.3.
#[test]
fn a_branch_empties_the_pipeline() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "ldr r0, [r1]\n b 1f\n 1: ldr r0, [r1]\n bl 2f\n 2: ldrh.w r0, [lr, #-1]"
    ));
    assert_eq!(cycles(&code, pointers), [2, 2, 2, 2, 2]);
}

/// Exception entry and return empty the pipeline: the first instruction
/// after either does not wait for the SP that stacking or unstacking
/// wrote.
///
/// 100166 0001-04 section 3.3.3.
#[test]
fn exceptions_empty_the_pipeline() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            svc #0
            ldr.w r0, [sp, #-4]
            b .
            .thumb_func
        svc:
            ldr r0, [sp]
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    // SVC with the entry, the handler's load, BX LR with the return, and
    // the load after it.
    let steps: Vec<u32> = (0..4).map(|_| m.step().unwrap()).collect();
    assert_eq!(steps, [12, 2, 10, 2]);
}

/// An exception taken after an instruction that wrote a register empties
/// the pipeline: the handler's first load through that register does not
/// wait for it.
///
/// 100166 0001-04 section 3.3.3.
#[test]
fn an_interrupt_empties_the_pipeline() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 14
            .word pendsv
            .org 4 * 48
            .thumb_func
        main:
            adds r6, #4
            b .
            .thumb_func
        pendsv:
            ldr r0, [r6]
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    m.cpu.r[6] = RAM_BASE;
    m.step().unwrap();
    // ICSR.PENDSVSET.
    m.cpu.scs.write(0xD04, Size::Word, 1 << 28, 0, 0).unwrap();
    assert_eq!(m.step().unwrap(), 12, "entry");
    assert_eq!(m.cpu.ipsr, PENDSV);
    assert_eq!(m.step().unwrap(), 2, "the handler's load");
}

/// Which encodings are loads and stores, the registers their addresses use,
/// and whether they pipeline.
///
/// DDI 0403E.e A5.2.4, A5.3.5 to A5.3.10.
#[test]
fn the_loads_and_stores_name_their_address_registers() {
    use crate::v7m::cpu::pipeline::{Pipeline, address_use};
    let uses = |code: &[u16]| {
        let wide = code[0] >> 11 >= 0b11101;
        address_use(code[0], wide.then(|| code[1]))
    };
    let (load, store, blocking) = ((true, true), (true, false), (false, false));
    for (code, regs, kind) in [
        (code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1, r2]")), 0b110, load),
        (code(thumb_asm!(cpu = "cortex-m4", "strb r0, [r3, #1]")), 0b1000, store),
        (code(thumb_asm!(cpu = "cortex-m4", "strh r0, [r3, #2]")), 0b1000, store),
        (code(thumb_asm!(cpu = "cortex-m4", "ldrh r0, [r3, #2]")), 0b1000, load),
        (code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [sp, #4]")), 1 << 13, load),
        (code(thumb_asm!(cpu = "cortex-m4", "pop {r0}")), 1 << 13, blocking),
        (code(thumb_asm!(cpu = "cortex-m4", "stm r2!, {r0}")), 0b100, blocking),
        (code(thumb_asm!(cpu = "cortex-m4", "ldr.w r0, [r9, r10, lsl #1]")), 0x600, load),
        (code(thumb_asm!(cpu = "cortex-m4", "str.w r0, [r9, #-4]")), 0x200, store),
        (code(thumb_asm!(cpu = "cortex-m4", "ldrb.w r0, [r9], #1")), 0x200, load),
        (code(thumb_asm!(cpu = "cortex-m4", "strex r0, r1, [r9]")), 0x200, load),
        (code(thumb_asm!(cpu = "cortex-m4", "ldrexh r0, [r9]")), 0x200, load),
        (code(thumb_asm!(cpu = "cortex-m4", "tbb [r9, r10]")), 0x600, blocking),
        (code(thumb_asm!(cpu = "cortex-m4", "ldrd r0, r1, [r9]")), 0x200, blocking),
        (code(thumb_asm!(cpu = "cortex-m4", "ldmdb r9, {r0, r1}")), 0x200, blocking),
        (code(thumb_asm!(cpu = "cortex-m4", "ldr.w pc, [r9]")), 0x200, blocking),
    ] {
        let used = uses(&code).unwrap_or_else(|| panic!("{code:x?} is a load or store"));
        assert_eq!(used.regs, regs, "{code:x?}");
        let leaves = used.leaves == Pipeline::Load;
        assert_eq!((used.pipelines, leaves), kind, "{code:x?}");
    }
    for code in [
        code(thumb_asm!(cpu = "cortex-m4", "adds r0, r1, r2")),
        code(thumb_asm!(cpu = "cortex-m4", "pld [r0]")),
        code(thumb_asm!(cpu = "cortex-m4", "pli [r0]")),
        code(thumb_asm!(cpu = "cortex-m4", "mul r0, r1, r2")),
    ] {
        assert_eq!(uses(&code), None, "{code:x?}");
    }
}
