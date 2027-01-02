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
/// two, three and four cycles.
///
/// 100166 0001-04 section 3.3.3 gives the second, LDR R0,[R1,R2]; STR
/// R0,[R3,#20], "normally three cycles total". A revision Y STM32F303RET6
/// takes two: the STR after a load takes no cycle of its own.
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
    assert_eq!(totals, [3, 2, 3, 4]);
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
/// before the branch, nor waits for the link register BL wrote. The LDRH
/// takes one more, as a 32-bit instruction at a halfword address that BL
/// lands on.
///
/// 100166 0001-04 table 3-1 and section 3.3.3. The cycle more is that of a
/// revision Y STM32F303RET6.
#[test]
fn a_branch_empties_the_pipeline() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "ldr r0, [r1]\n b 1f\n 1: ldr r0, [r1]\n bl 2f\n 2: ldrh.w r0, [lr, #-1]"
    ));
    assert_eq!(cycles(&code, pointers), [2, 2, 2, 2, 3]);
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
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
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
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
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
    use crate::v7m::cpu::pipeline::{Leaves, address_use};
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
        let leaves = used.leaves == Leaves::Load;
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

/// Registers pointing at SRAM, r1 and r5, at flash, r3, and at SHCSR on
/// the PPB, r4. r0 is 0.
fn buses(m: &mut M4) {
    m.cpu.r[..6].copy_from_slice(&[0, RAM_BASE, 0, FLASH_BASE, SHCSR, RAM_BASE + 0x40]);
}

/// A load from flash, on the DCode bus, does not pipeline with one from
/// SRAM, on the system bus, either way round. Two from flash do.
///
/// 100166 0001-04 section 3.3.3 and table 3-3, which gives each region its
/// bus. That pipelining needs both on one bus is what a revision Y
/// STM32F303RET6 does.
#[test]
fn loads_pipeline_only_on_the_same_bus() {
    let sram_flash = code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]\n ldr r2, [r3]"));
    let flash_sram = code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r3]\n ldr r0, [r1]"));
    let flash_flash = code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r3]\n ldr r2, [r3, #4]"));
    let sram_ppb = code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]\n ldr r2, [r4]"));
    let totals = [sram_flash, flash_sram, flash_flash, sram_ppb].map(|code| cycles(&code, buses));
    assert_eq!(totals, [[2, 2], [2, 2], [2, 1], [2, 2]]);
}

/// A store after a load on the same bus takes no cycle of its own.
///
/// 100166 0001-04 section 3.3.3: "one cycle is removed from the cost of the
/// next instruction". That this leaves the STR none is what a revision Y
/// STM32F303RET6 does.
#[test]
fn a_store_after_a_load_takes_no_cycle() {
    let code =
        code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]\n str r0, [r1, #4]\n strh r0, [r5]"));
    assert_eq!(cycles(&code, buses), [2, 0, 1]);
}

/// An access right after a store to another bus waits a cycle, a load or a
/// store. On the same bus, or with an instruction between, it does not.
///
/// 100166 0001-04 section 3.5: "If the write buffer is full, subsequent
/// accesses to the bus stall until the write buffer has drained." The cycle
/// is that of a revision Y STM32F303RET6.
#[test]
fn an_access_after_a_store_to_another_bus_waits_a_cycle() {
    let load = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r3]"));
    let store = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n str r0, [r4]"));
    let same = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r5]"));
    let between = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n nop\n ldr r2, [r3]"));
    assert_eq!(cycles(&load, buses), [1, 3]);
    assert_eq!(cycles(&store, buses), [1, 3]);
    assert_eq!(cycles(&same, buses), [1, 2]);
    assert_eq!(cycles(&between, buses), [1, 1, 2]);
}

/// Where the chip's SRAM has a load wait after a store, a load from it takes a
/// cycle more right after a store of 1 cycle to it, whatever the addresses, and
/// does not pipeline after an unaligned one. Nothing else waits: a load after
/// another store of 2 cycles or more or with an instruction between, a second
/// load, a store, or a load from another bus.
///
/// The cycles are those of an STM32F411RET6. No document gives them.
#[test]
fn a_load_waits_after_a_store_to_an_sram_that_delays_it() {
    let pairs = |delays: bool| {
        let cycles = |code: &[u16]| {
            let mut m = machine(code);
            if delays {
                m.mem.store_delays();
            }
            buses(&mut m);
            m.cpu.r[6] = 4;
            m.cpu.r[7] = RAM_BASE + 0x80;
            let start = m.cycles();
            while m.cpu.pc != end(code) {
                m.step().unwrap();
            }
            m.cycles() - start
        };
        [
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r1]")),
            code(thumb_asm!(cpu = "cortex-m4", "strb r0, [r1]\n ldrb r2, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r5]\n ldr r2, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldm r5, {r2, r3}")),
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldrd r2, r3, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r5]\n str r0, [r1]\n ldr r2, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "str.w r0, [r1, #2]\n ldr r2, [r5]")),
            // Without the delay.
            code(thumb_asm!(cpu = "cortex-m4", "str.w r0, [r1, #2]\n ldm r5, {r2, r3}")),
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1, r6]\n ldr r2, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "stm r7, {r0, r2}\n ldr r2, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "strd r0, r2, [r1]\n ldr r2, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n nop\n ldr r2, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n str r0, [r5]")),
            code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r3]")),
        ]
        .map(|code| cycles(&code))
    };
    assert_eq!(pairs(true), [4, 4, 4, 5, 5, 5, 5, 5, 6, 4, 5, 5, 4, 2, 4]);
    assert_eq!(pairs(false), [3, 3, 3, 4, 4, 4, 4, 4, 6, 4, 5, 5, 4, 2, 4]);
}

/// A store to the PPB, which has no write buffer, takes 2 cycles, as a load
/// does. The next access on the PPB pipelines with it, and one on another
/// bus does not wait.
///
/// 100166 0001-04 section 3.3.3: "If the store is to the write buffer, and
/// the write buffer is full or not enabled, the next instruction is delayed
/// until the store can complete." The cycles are those of a revision Y
/// STM32F303RET6.
#[test]
fn a_store_to_the_ppb_takes_2_cycles() {
    let alone = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r4]"));
    let ppb = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r4]\n ldr r2, [r4]"));
    let sram = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r4]\n ldr r2, [r1]"));
    assert_eq!(cycles(&alone, buses), [2]);
    assert_eq!(cycles(&ppb, buses), [2, 1]);
    assert_eq!(cycles(&sram, buses), [2, 2]);
}

/// The access after an unaligned store pipelines with it, as after a load.
///
/// 100166 0001-04 section 3.3.3. The cycles are those of a revision Y
/// STM32F303RET6.
#[test]
fn an_access_after_an_unaligned_store_pipelines() {
    let load = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1, #1]\n ldr r2, [r1, #8]"));
    let flash = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1, #2]\n ldr r2, [r3]"));
    assert_eq!(cycles(&load, buses), [4, 1]);
    assert_eq!(cycles(&flash, buses), [3, 2]);
}

/// A 16-bit shift by a register is a data processing operation as any
/// other: a load through its result waits a cycle.
///
/// 100166 0001-04 section 3.3.3: "any load or store that generates an
/// address dependent on the result of a preceding data processing operation
/// stalls the pipeline for an additional cycle".
#[test]
fn a_load_through_the_result_of_a_shift_by_a_register_stalls() {
    for shift in [
        code(thumb_asm!(cpu = "cortex-m4", "lsls r1, r7\n ldr r0, [r1]")),
        code(thumb_asm!(cpu = "cortex-m4", "lsrs r1, r7\n ldr r0, [r1]")),
        code(thumb_asm!(cpu = "cortex-m4", "asrs r1, r7\n ldr r0, [r1]")),
        code(thumb_asm!(cpu = "cortex-m4", "rors r1, r7\n ldr r0, [r1]")),
    ] {
        assert_eq!(cycles(&shift, pointers), [1, 3]);
    }
}

/// A NOP or YIELD right after a single load or store of 2 cycles or more takes
/// no cycle, and a second NOP takes its own.
///
/// 100166 0001-04 does not say. The cycles are those of an STM32F411RET6
/// without wait states.
#[test]
fn a_nop_after_a_load_takes_no_cycle() {
    let load = code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r1]\n nop\n nop"));
    let flash = code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r3]\n nop.w"));
    let yields = code(thumb_asm!(cpu = "cortex-m4", "ldrb r2, [r1, r0]\n yield\n yield"));
    let unaligned = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1, #2]\n nop"));
    let ppb = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r4]\n nop"));
    let offset = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1, r0]\n nop"));
    assert_eq!(cycles(&load, buses), [2, 0, 1]);
    assert_eq!(cycles(&flash, buses), [2, 0]);
    assert_eq!(cycles(&yields, buses), [2, 0, 1]);
    assert_eq!(cycles(&unaligned, buses), [3, 0]);
    assert_eq!(cycles(&ppb, buses), [2, 0]);
    assert_eq!(cycles(&offset, buses), [2, 0]);
}

/// A NOP takes its cycle after a store of 1 cycle, after LDM, LDRD and POP, and
/// after an instruction that is not a load or store. So does SEV after a load.
///
/// 100166 0001-04 does not say. The cycles are those of an STM32F411RET6
/// without wait states.
#[test]
fn a_nop_takes_its_cycle_after_other_instructions() {
    let store = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n nop"));
    let several = code(thumb_asm!(cpu = "cortex-m4", "ldm r1, {r2, r6, r7}\n nop"));
    let dual = code(thumb_asm!(cpu = "cortex-m4", "ldrd r2, r6, [r1]\n nop"));
    let multiply = code(thumb_asm!(cpu = "cortex-m4", "mul r2, r0, r0\n nop"));
    let sev = code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r1]\n sev"));
    assert_eq!(cycles(&store, buses), [1, 1]);
    assert_eq!(cycles(&several, buses), [4, 1]);
    assert_eq!(cycles(&dual, buses), [3, 1]);
    assert_eq!(cycles(&multiply, buses), [1, 1]);
    assert_eq!(cycles(&sev, buses), [2, 1]);
}

/// Behind a NOP that takes no cycle, a load takes its 2 and a store its 1, and
/// IT does not fold.
///
/// 100166 0001-04 does not say. The cycles are those of an STM32F411RET6
/// without wait states.
#[test]
fn nothing_pipelines_or_folds_behind_an_overlapped_nop() {
    let load = code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r1]\n nop\n ldr r2, [r5]"));
    let through =
        code(thumb_asm!(cpu = "cortex-m4", "str r1, [r1]\n ldr r5, [r1]\n nop\n ldr r2, [r5]"));
    let store = code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r1]\n nop\n str r0, [r5]"));
    let it = code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r1]\n nop\n it eq\n moveq r2, r0"));
    assert_eq!(cycles(&load, buses), [2, 0, 2]);
    assert_eq!(cycles(&through, buses), [1, 2, 0, 2]);
    assert_eq!(cycles(&store, buses), [2, 0, 1]);
    assert_eq!(cycles(&it, buses), [2, 0, 1, 1]);
}

/// A store with a register offset does not hold up the next access, on
/// whichever bus.
///
/// 100166 0001-04 does not say. The cycles are those of an STM32F411RET6
/// without wait states.
#[test]
fn an_access_after_a_store_with_a_register_offset_does_not_wait() {
    let flash = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1, r0]\n ldr r2, [r3]"));
    let ppb = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1, r0]\n ldr r2, [r4]"));
    assert_eq!(cycles(&flash, buses), [2, 2]);
    assert_eq!(cycles(&ppb, buses), [2, 2]);
}
