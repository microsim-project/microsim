//! When the flash and the RAM answer the core. 4413_417 v1.11 sections 4.1.3.1,
//! 4.2 and 4.3.8.
//!
//! The cycles are those that an nRF52840-QIAA-D takes for the same programs,
//! but where a test says otherwise. They start at a multiple of 16 bytes, and
//! are called from the RAM.

use microsim_asm::thumb_asm;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use crate::chip::{Bus, chip, word};

const CONFIG: u32 = 0x4001_E504;
const ICACHECNF: u32 = 0x4001_E540;
const IHIT: u32 = 0x4001_E548;
const IMISS: u32 = 0x4001_E54C;

const RAM: u32 = 0x2000_0000;
/// The program in the flash, the same in the RAM, and that again at its address
/// for code, and its data. They are at multiples of the cache's size.
const PROGRAM: u32 = 0x4000;
const IN_RAM: u32 = RAM + 0x1_0000;
const IN_CODE_RAM: u32 = 0x0081_0000;
const DATA: u32 = 0x8000;

/// Does what the list at 0x2000_1000 says, from the RAM. An entry is an
/// address and a value to write there, or a command and its operand: 0 runs
/// the program at an address and stores its cycles from 0x2000_2000, 2 waits
/// that many times round a loop, 3 stores the register at an address, and 1
/// ends the list.
const RUNNER: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x20000000",
    "
        .thumb_func
    main:
        ldr r0, =0xE000EDFC
        ldr r1, =0x01000000
        str r1, [r0]
        ldr r0, =0xE0001000
        movs r1, #1
        str r1, [r0]
        ldr r8, =0x20001000
        ldr r11, =0x20002000
    next:
        ldrd r1, r2, [r8], #8
        cmp r1, #3
        bhi write
        beq read
        cmp r1, #2
        beq wait
        cbnz r1, done
        push {r8, r11}
        orr r9, r2, #1
        ldr r4, =0x8000
        ldr r0, =0x2002F000
        ldr r1, =0x20000800
        ldr r12, =0xE0001004
        mov r2, #77
        mov r3, #0
        ldr r6, [r4, #1536]
        blx r9
        pop {r8, r11}
        str r0, [r11], #4
        b next
    write:
        str r2, [r1]
        isb
        b next
    read:
        ldr r1, [r2]
        str r1, [r11], #4
        b next
        .balign 8
    wait:
        subs r2, #1
        bne wait
        b next
    done:
        b .
        .ltorg
    "
);

/// Before a program, 28 bytes: MOV r8, LR; MOVW r5, #12; NOP; NOP.W; CMP r3,
/// r3; three NOPs; ISB, and LDR.W r10, [r12], which reads CYCCNT.
const BEFORE: [u16; 14] = [
    0x46F0, 0xF240, 0x050C, 0xBF00, 0xF3AF, 0x8000, 0x429B, 0xBF00, 0xBF00, 0xBF00, 0xF3BF, 0x8F6F,
    0xF8DC, 0xA000,
];
/// After it: LDR.W r11, [r12]; SUB.W r0, r11, r10; BX r8, and NOPs.
const AFTER: [u16; 9] = [0xF8DC, 0xB000, 0xEBAB, 0x000A, 0x4740, 0xBF00, 0xBF00, 0xBF00, 0xBF00];

/// The halfwords of a program from `thumb_asm!`.
fn code(elf: &[u8]) -> Vec<u16> {
    let segments = elf_parse(elf, EM_ARM).unwrap();
    segments[0].data.chunks(2).map(|h| u16::from_le_bytes([h[0], h[1]])).collect()
}

/// What the runs of `body` return, as `list` says.
fn run(body: &[u16], list: &[(u32, u32)]) -> Vec<u32> {
    let mut mcu = chip();
    let program: Vec<u8> =
        [&BEFORE[..], body, &AFTER].concat().iter().flat_map(|half| half.to_le_bytes()).collect();
    let vectors = [RAM + 0x3_0000, RAM | 1].iter().flat_map(|word| word.to_le_bytes()).collect();
    let mut segments = elf_parse(RUNNER, EM_ARM).unwrap();
    segments.push(Segment { addr: 0, data: vectors });
    for addr in [PROGRAM, PROGRAM + 2048, PROGRAM + 3072] {
        segments.push(Segment { addr, data: program.clone() });
    }
    segments.push(Segment { addr: IN_RAM, data: program });
    segments.push(Segment { addr: DATA, data: vec![0; 2048] });
    mcu.load(&segments).unwrap();
    for (at, &(address, value)) in (RAM + 0x1000..).step_by(8).zip(list.iter().chain(&[(1, 0)])) {
        mcu.set(at, address);
        mcu.set(at + 4, value);
    }
    mcu.run_until(Time::from_ms(1)).unwrap();
    let runs = list.iter().filter(|&&(address, _)| address == 0 || address == 3).count();
    (0..runs as u32).map(|run| word(&mcu, RAM + 0x2000 + 4 * run)).collect()
}

const RUN: (u32, u32) = (0, PROGRAM);
/// The cache has started after this.
const WAIT: (u32, u32) = (2, 400);
const CACHE: (u32, u32) = (ICACHECNF, 1);
const NO_CACHE: (u32, u32) = (ICACHECNF, 0);

/// The cycles of a program from the flash with the cache off, with it on and
/// empty, and when that has the program, and from the RAM and the Code RAM.
fn cycles(elf: &[u8]) -> [u32; 5] {
    let ram = [(0, IN_RAM), (0, IN_RAM), (0, IN_CODE_RAM), (0, IN_CODE_RAM)];
    let times = run(&code(elf), &[&[RUN, RUN, CACHE, WAIT, RUN, RUN], &ram[..]].concat());
    [times[1], times[2], times[3], times[5], times[7]]
}

/// The flash reads a row of 16 bytes at a time, and the system bus a word in
/// two cycles (100166 0001-04 section 2.3.1). Instructions of 16 bits hide most
/// of that, and those of 32 bits do not.
#[test]
fn code_waits_for_its_rows() {
    let nops = thumb_asm!(cpu = "cortex-m4", ".rept 16\n nop\n .endr");
    let wide = thumb_asm!(cpu = "cortex-m4", ".rept 16\n movw r6, #1\n .endr");
    assert_eq!(cycles(nops), [18, 19, 17, 18, 17]);
    assert_eq!(cycles(wide), [25, 29, 18, 34, 18]);
}

/// Twelve times round 5 MOVS: each time the core fetches the row after the
/// loop, and leaves that too early for the cache to keep it. So the cache reads
/// it again each time, until the loop ends. The loop of 4 MOVW has none such.
#[test]
fn loops_wait_for_their_rows() {
    let one =
        thumb_asm!(cpu = "cortex-m4", "1:\n .rept 5\n movs r7, #1\n .endr\n subs r5, #1\n bne 1b");
    let other =
        thumb_asm!(cpu = "cortex-m4", "1:\n .rept 4\n movw r6, #1\n .endr\n subs r5, #1\n bne 1b");
    assert_eq!(cycles(one), [152, 131, 97, 120, 97]);
    assert_eq!(cycles(other), [153, 90, 85, 166, 85]);
}

/// B, an untaken BNE, and BL with BX LR, at which the core has fetched ahead.
#[test]
fn branches_wait_for_their_targets() {
    let taken = thumb_asm!(
        cpu = "cortex-m4",
        "b 1f\n .rept 20\n nop\n .endr\n 1:\n .rept 3\n movw r6, #1\n movs r7, #1\n .endr"
    );
    let untaken = thumb_asm!(
        cpu = "cortex-m4",
        "bne 1f\n .rept 9\n movw r6, #1\n .endr\n 1:\n .rept 3\n movw r6, #1\n .endr"
    );
    let call = thumb_asm!(
        cpu = "cortex-m4",
        "
            .rept 2
            bl 1f
            movw r6, #1
            movs r7, #1
            .endr
            b 2f
            .rept 7
            nop
            .endr
        1:
            movs r7, #1
            bx lr
        2:
            movw r6, #1
            movs r7, #1
        "
    );
    assert_eq!(cycles(taken), [15, 18, 10, 16, 10]);
    assert_eq!(cycles(untaken), [27, 30, 15, 30, 15]);
    assert_eq!(cycles(call), [33, 28, 21, 38, 21]);
}

/// A load and a fetch meet on the system bus. On the ICode bus the code is in
/// another slave of the RAM than the data.
#[test]
fn loads_from_the_ram_wait_for_fetches() {
    let loads = thumb_asm!(
        cpu = "cortex-m4",
        ".rept 4\n ldr r6, [r1]\n .endr\n .rept 3\n movs r7, #1\n .endr"
    );
    assert_eq!(cycles(loads), [10, 11, 10, 12, 10]);
}

/// The cache is on the ICODE bus, so data waits for its row with the cache on
/// too: two rows in turn, one after the other, and literals.
#[test]
fn data_waits_for_its_rows() {
    let turns = thumb_asm!(cpu = "cortex-m4", ".rept 4\n ldr r6, [r4]\n ldr r6, [r4, #32]\n .endr");
    let rows = thumb_asm!(
        cpu = "cortex-m4",
        "
            nop
            ldr r6, [r4]
            .rept 3
            movs r7, #1
            .endr
            ldr r6, [r4, #16]
            .rept 3
            movs r7, #1
            .endr
            ldr r6, [r4, #32]
            .rept 3
            movs r7, #1
            .endr
            ldr r6, [r4]
        "
    );
    assert_eq!(cycles(turns), [37, 38, 35, 35, 35]);
    assert_eq!(cycles(rows), [35, 32, 31, 32, 31]);
}

/// 16 MOVW, which take 25 cycles with the cache off, 29 if it is empty and 18
/// if it has them.
const WIDE: &[u8] = thumb_asm!(cpu = "cortex-m4", ".rept 16\n movw r6, #1\n .endr");

/// Section 4.3.9.9: disabling the cache "Invalidates all cache entries".
#[test]
fn disabling_the_cache_empties_it() {
    let list = [CACHE, WAIT, RUN, RUN, CACHE, RUN, NO_CACHE, RUN, CACHE, WAIT, RUN, RUN];
    assert_eq!(run(&code(WIDE), &list), [29, 18, 18, 25, 29, 18]);
}

/// Section 4.3.10.2: the cache has 2048 bytes. Code as far apart has the same
/// lines on the chip, and 1024 bytes more do not.
#[test]
fn code_of_the_same_lines_empties_them() {
    let after = |other| [CACHE, WAIT, RUN, RUN, (0, PROGRAM + other), RUN];
    assert_eq!(run(&code(WIDE), &after(2048)), [29, 18, 29, 29]);
    assert_eq!(run(&code(WIDE), &after(3072)), [29, 18, 29, 18]);
}

/// The document does not say that the cache has to start. On the chip it
/// answers from 167 cycles after it is enabled. These programs start 6 cycles
/// apart around that. The last but one has its first rows only just before, so
/// that the cache reads none twice.
#[test]
fn the_cache_starts_after_a_while() {
    let times = (9..17).map(|wait| run(&code(WIDE), &[CACHE, (2, wait), RUN])[0]);
    assert_eq!(times.collect::<Vec<_>>(), [25, 26, 27, 28, 29, 29, 27, 29]);
}

/// Section 4.3.9.3: "Enabling write or erase will invalidate the cache and keep
/// it invalidated." On the chip each fetch waits for the flash then, which
/// makes code slower than without the cache. What follows is a cycle or two
/// faster there the first time.
#[test]
fn enabling_a_write_or_an_erase_keeps_the_cache_empty() {
    for enable in [1, 2] {
        let list = [CACHE, WAIT, RUN, RUN, (CONFIG, enable), RUN, RUN, (CONFIG, 0), RUN, RUN];
        assert_eq!(run(&code(WIDE), &list), [29, 18, 51, 51, 29, 18]);
        let nops = thumb_asm!(cpu = "cortex-m4", ".rept 24\n nop\n .endr");
        assert_eq!(run(&code(nops), &list), [27, 25, 39, 39, 27, 25]);
    }
}

/// Section 4.3.8: IHIT and IMISS count "every instruction cache hit or miss",
/// which on the chip is for each word. Until the cache works they are all hits.
/// The profiling takes no time.
///
/// The first program branches over a NOP, and the other goes 12 times round an
/// empty loop. On the chip, others have a hit fewer than here.
#[test]
fn the_counters_count_each_fetch() {
    const PROFILE: (u32, u32) = (ICACHECNF, 0x101);
    const COUNT: [(u32, u32); 5] = [(IHIT, 0), (IMISS, 0), RUN, (3, IMISS), (3, IHIT)];
    let branch = thumb_asm!(
        cpu = "cortex-m4",
        "b 1f\n nop\n 1:\n .rept 3\n movw r6, #1\n movs r7, #1\n .endr"
    );
    let round = thumb_asm!(cpu = "cortex-m4", "1:\n subs r5, #1\n bne 1b");
    let counts = |elf| run(&code(elf), &[&[PROFILE, WAIT][..], &COUNT, &COUNT].concat());
    assert_eq!(counts(branch), [14, 6, 15, 10, 0, 21]);
    assert_eq!(counts(round), [39, 5, 45, 37, 0, 50]);
    let early = run(&code(branch), &[&[(ICACHECNF, 0), PROFILE][..], &COUNT].concat());
    assert_eq!(early, [12, 0, 21]);
    let off = run(&code(branch), &[&[PROFILE, CACHE, WAIT][..], &COUNT].concat());
    assert_eq!(off, [14, 0, 0]);
}
