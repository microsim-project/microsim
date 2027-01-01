//! The two cores of the RP2350, and what links them. The boot ROM is one of the
//! test's own, in which both start the same program in the SRAM.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8, if no other document is named.

use microsim_arm::Size::Word;
use microsim_asm::{riscv_asm, thumb_asm};
use microsim_core::{ComponentFault, FindingKind};
use microsim_loader::{EM_ARM, EM_RISCV, elf_parse};
use microsim_rp::rp2350::{Architecture, Config, Param, Standalone, device};

use crate::rp2350::{CLR, SRAM, fault};

const SIO: u32 = 0xD000_0000;
const RESETS: u32 = 0x4002_0000;
const IO_BANK0: u32 = 0x4002_8000;
const DMA_CH0: u32 = 0x5000_0000;
/// The bits of IO_BANK0 and PADS_BANK0 (table 545).
const BANK0: u32 = 1 << 6 | 1 << 9;

const PSM_FRCE_OFF: u32 = 0x4001_8004;
const PROC1: u32 = 1 << 24;
const ARCHSEL: u32 = 0x4012_0158;
const ARCHSEL_STATUS: u32 = 0x4012_015C;

// FIFO_ST (table 37).
const VLD: u32 = 1 << 0;
const RDY: u32 = 1 << 1;
const WOF: u32 = 1 << 2;

/// What an RCP with a valid salt and one without answer to `rcp_canary_status`.
const VALID: u32 = 0xA500_A500;
const INVALID: u32 = 0x00C3_00C3;

/// Thumb instructions, linked at the start of the SRAM.
macro_rules! thumb {
    ($text:literal) => {
        thumb_asm!(cpu = "cortex-m33", base = "0x20000000", $text)
    };
}

/// RISC-V instructions, linked where a Hazard3 starts.
macro_rules! riscv {
    ($text:literal) => {
        riscv_asm!(base = "0x20001000", $text)
    };
}

pub(crate) use riscv;
pub(crate) use thumb;

/// A ROM that starts a Cortex-M33 at the start of the SRAM, and a Hazard3 at
/// 0x2000_1000.
fn rom() -> Vec<u8> {
    let mut rom = vec![0; 0x8000];
    rom[..4].copy_from_slice(&(SRAM + 0x8000).to_le_bytes());
    rom[4..8].copy_from_slice(&(SRAM | 1).to_le_bytes());
    // lui t0, 0x20001 and jr t0, at the "RISC-V Entry Point" of section 5.4.1.
    rom[0x7DFC..0x7E00].copy_from_slice(&0x2000_12B7_u32.to_le_bytes());
    rom[0x7E00..0x7E04].copy_from_slice(&0x0002_8067_u32.to_le_bytes());
    rom
}

pub(crate) fn chip(architecture: Architecture) -> Standalone {
    let config = Config::new(device(), &rom()).part("RP2350A").params(Param::Typical);
    let mut mcu = Standalone::new(config.boot_arch(architecture)).unwrap();
    mcu.write(RESETS + CLR, Word, BANK0).unwrap();
    mcu
}

/// Two Cortex-M33s with `elf` in the SRAM, after `cycles`.
pub(crate) fn arms(elf: &[u8], cycles: u64) -> Standalone {
    let mut mcu = chip(Architecture::Arm);
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.run(cycles).unwrap();
    mcu
}

/// The registers of `core`, a Cortex-M33.
pub(crate) fn r(mcu: &Standalone, core: usize) -> [u32; 13] {
    let cpu = mcu.core(core).cortex_m33().expect("the core is a Cortex-M33");
    cpu.r[..13].try_into().unwrap()
}

/// The register x`register` of `core`, a Hazard3.
pub(crate) fn x(mcu: &Standalone, core: usize, register: usize) -> u32 {
    mcu.core(core).hazard3().expect("the core is a Hazard3").x(register)
}

/// What register `register` of each Cortex-M33 holds.
pub(crate) fn both(mcu: &Standalone, register: usize) -> [u32; 2] {
    [0, 1].map(|core| r(mcu, core)[register])
}

/// Have the power-on state machine reset core 1, and run on.
fn core_1_reset(mcu: &mut Standalone) {
    mcu.write(PSM_FRCE_OFF, Word, PROC1).unwrap();
    mcu.write(PSM_FRCE_OFF, Word, 0).unwrap();
    mcu.run(200).unwrap();
}

// ---- the cores ----

/// Table 18: CPUID "is 0 when read from core 0, and 1 when read from core 1".
/// Table 384 and the register's listing: MHARTID is the same for a Hazard3.
#[test]
fn each_core_reads_its_own_number() {
    let mcu = arms(thumb!("ldr r0, =0xD0000000\nldr r1, [r0]\nadds r2, r1, #7\nb ."), 100);
    assert_eq!(both(&mcu, 2), [7, 8]);

    let mut mcu = chip(Architecture::RiscV);
    let program = riscv!("lui a0, 0xD0000\nlw a1, 0(a0)\ncsrr a2, mhartid\naddi a3, a2, 7\nj .");
    mcu.load(&elf_parse(program, EM_RISCV).unwrap()).unwrap();
    mcu.run(100).unwrap();
    assert_eq!([0, 1].map(|core| [11, 12, 13].map(|n| x(&mcu, core, n))), [[0, 0, 7], [1, 1, 8]]);
}

/// Table 209, SYSRESETREQ: it "resets only the core on which SYSRESETREQ is
/// asserted, and not the wider system".
#[test]
fn sysresetreq_of_core_1_leaves_core_0_running() {
    let mut mcu = arms(
        thumb!(
            "
            ldr r0, =0xD0000000
            ldr r1, [r0]
            ldr r2, =0x20002000
            ldr r3, [r2, r1, lsl #2]
            adds r3, #1
            str r3, [r2, r1, lsl #2]
            cbz r1, 1f
            cmp r3, #3
            beq 1f
            ldr r2, =0xE000ED0C
            ldr r3, =0x05FA0004
            str r3, [r2]
        1:  b 1b
            "
        ),
        1_000,
    );
    assert_eq!([0x2000, 0x2004].map(|at| mcu.read(SRAM + at, Word).unwrap()), [1, 3]);
}

/// Table 563: PROC1 of FRCE_OFF is bit 24. Section 3.9: a core samples ARCHSEL
/// "when a processor reset is removed", and "ARCHSEL has one bit for each
/// processor socket" (section 3.9.2).
#[test]
fn a_reset_of_core_1_alone_starts_the_processor_that_archsel_selects() {
    let mut mcu = arms(thumb!("1: adds r4, #1\nb 1b"), 100);
    mcu.load(&elf_parse(riscv!("li a0, 42\nj ."), EM_RISCV).unwrap()).unwrap();
    mcu.write(ARCHSEL, Word, 0b10).unwrap();
    assert_eq!(mcu.core(1).architecture(), Architecture::Arm, "it has not been reset");
    mcu.write(PSM_FRCE_OFF, Word, PROC1).unwrap();
    let before = r(&mcu, 0)[4];
    mcu.run(50).unwrap();
    assert_eq!(mcu.core(1).architecture(), Architecture::Arm, "it is held in reset");
    mcu.write(PSM_FRCE_OFF, Word, 0).unwrap();
    mcu.run(50).unwrap();
    assert_eq!(mcu.core(1).architecture(), Architecture::RiscV);
    assert_eq!(x(&mcu, 1, 10), 42);
    assert_eq!(mcu.core(0).architecture(), Architecture::Arm);
    assert!(r(&mcu, 0)[4] > before + 20, "core 0 runs on");
    assert_eq!(mcu.read(ARCHSEL_STATUS, Word), Ok(0b10));
}

// ---- what the cores share ----

/// Section 3.9.2: "a shared variable can be safely, concurrently accessed by an
/// Arm processor performing ldrex, strex instructions and a RISC-V processor
/// performing amoadd.w instructions".
#[test]
fn an_arm_and_a_risc_v_core_count_together() {
    let mut mcu = chip(Architecture::Arm);
    let arm = thumb!(
        "
        ldr r0, =0xD0000000
        ldr r1, [r0]
        cmp r1, #1
        beq .
        ldr r0, =0xE000E008
        mov r1, #(1 << 29)
        str r1, [r0]
        ldr r0, =0x20002000
        movs r4, #200
    1:  ldrex r1, [r0]
        adds r1, #1
        strex r2, r1, [r0]
        add r5, r2
        cmp r2, #0
        bne 1b
        subs r4, #1
        bne 1b
        b .
        "
    );
    let riscv = riscv!(
        "
        lui a0, 0x20002
        li a1, 1
        li a2, 200
    1:  amoadd.w zero, a1, (a0)
        addi a2, a2, -1
        bnez a2, 1b
        j .
        "
    );
    mcu.load(&elf_parse(arm, EM_ARM).unwrap()).unwrap();
    mcu.load(&elf_parse(riscv, EM_RISCV).unwrap()).unwrap();
    mcu.write(ARCHSEL, Word, 0b10).unwrap();
    core_1_reset(&mut mcu);
    mcu.run(20_000).unwrap();
    assert_eq!(mcu.read(SRAM + 0x2000, Word), Ok(400));
    assert_ne!(r(&mcu, 0)[5], 0, "core 1 was in between at times");
}

/// Sections 3.3 and 3.4: an event of one core wakes the other. They have that
/// for two Arm and for two RISC-V cores. Of one of each only section 3.9.2 says
/// that the "two cores interoperate normally".
#[test]
fn an_event_wakes_the_other_core_of_either_architecture() {
    let arm = thumb!(
        "
        ldr r0, =0xD0000000
        ldr r1, [r0]
        cbnz r1, 1f
        movs r2, #100
    2:  subs r2, #1
        bne 2b
        sev
        wfe                 @ takes its own event
        wfe
        movs r7, #1
        b .
    1:  wfe
        movs r7, #1
        sev
        b .
        "
    );
    let mcu = arms(arm, 50);
    assert_eq!(both(&mcu, 7), [0, 0]);
    let mut mcu = mcu;
    mcu.run(1_000).unwrap();
    assert_eq!(both(&mcu, 7), [1, 1]);

    let riscv = riscv!(
        "
        slt x0, x0, x0      # h3.block
        li a0, 1
        slt x0, x0, x1      # h3.unblock
        j .
        "
    );
    let mut mcu = chip(Architecture::Arm);
    mcu.write(ARCHSEL, Word, 0b10).unwrap();
    mcu.write(PSM_FRCE_OFF, Word, PROC1).unwrap();
    mcu.write(PSM_FRCE_OFF, Word, 0).unwrap();
    mcu.load(&elf_parse(arm, EM_ARM).unwrap()).unwrap();
    mcu.load(&elf_parse(riscv, EM_RISCV).unwrap()).unwrap();
    mcu.run(50).unwrap();
    assert_eq!([r(&mcu, 0)[7], x(&mcu, 1, 10)], [0, 0]);
    mcu.run(1_000).unwrap();
    assert_eq!([r(&mcu, 0)[7], x(&mcu, 1, 10)], [1, 1]);
}

/// Have DMA channel 0 write a word of its own to `to`.
fn dma_write(mcu: &mut Standalone, to: u32) {
    mcu.write(RESETS + CLR, Word, 1 << 2).unwrap();
    for (offset, value) in [(0x0, SRAM), (0x4, to), (0x8, 1), (0xC, 0x3F << 17 | 2 << 2 | 1)] {
        mcu.write(DMA_CH0 + offset, Word, value).unwrap();
    }
}

/// Section 3.3: "Processors also receive an event signal from the global
/// monitor if their reservation is lost due to a write by a different master".
/// Section 3.4 has it for h3.block, for "another core or the system DMA". A
/// core that keeps its reservation sleeps on.
#[test]
fn a_write_of_the_dma_wakes_the_core_whose_reservation_it_ends() {
    // With EXTEXCLALL of ACTLR, without which the SRAM is not shared.
    let arm = thumb!(
        "
        ldr r0, =0xE000E008
        ldr r1, =1 << 29
        str r1, [r0]
        dsb
        ldr r0, =0xD0000000
        ldr r1, [r0]
        ldr r0, =0x20002000
        add r0, r0, r1, lsl #8
        ldrex r2, [r0]
        wfe
        movs r7, #1
        b .
        "
    );
    let riscv = riscv!(
        "
        csrr a0, mhartid
        slli a0, a0, 8
        lui a1, 0x20002
        add a0, a0, a1
        lr.w a1, (a0)
        slt x0, x0, x0      # h3.block
        li a7, 1
        j .
        "
    );
    let woke = |mcu: &Standalone, arch| match arch {
        Architecture::Arm => both(mcu, 7),
        Architecture::RiscV => [x(mcu, 0, 17), x(mcu, 1, 17)],
    };
    for arch in [Architecture::Arm, Architecture::RiscV] {
        let mut mcu = chip(arch);
        let (elf, machine) = match arch {
            Architecture::Arm => (arm, EM_ARM),
            Architecture::RiscV => (riscv, EM_RISCV),
        };
        mcu.load(&elf_parse(elf, machine).unwrap()).unwrap();
        mcu.run(100).unwrap();
        assert_eq!(woke(&mcu, arch), [0, 0], "{arch:?}");
        dma_write(&mut mcu, SRAM + 0x2100);
        mcu.run(100).unwrap();
        assert_eq!(woke(&mcu, arch), [0, 1], "{arch:?}");
        dma_write(&mut mcu, SRAM + 0x2000);
        mcu.run(100).unwrap();
        assert_eq!(woke(&mcu, arch), [1, 1], "{arch:?}");
    }
}

// ---- the FIFOs ----

/// Section 3.1.5: "Each FIFO is 32 bits wide and four entries deep". "Writing
/// to the outgoing FIFO while full" "does not affect the FIFO state", and sets
/// WOF.
#[test]
fn each_fifo_passes_four_words_to_the_other_core() {
    let mcu = arms(
        thumb!(
            "
            ldr r0, =0xD0000000
            ldr r1, [r0]
            lsls r1, #4
            movs r2, #4
        1:  adds r1, #1
            str r1, [r0, #0x54]
            subs r2, #1
            bne 1b
            ldr r3, [r0, #0x50]
            str r1, [r0, #0x54]
            ldr r4, [r0, #0x50]
            movs r2, #50
        1:  subs r2, #1
            bne 1b
            ldr r5, [r0, #0x58]
            ldr r6, [r0, #0x58]
            ldr r7, [r0, #0x58]
            ldr r8, [r0, #0x58]
            movs r2, #50
        1:  subs r2, #1
            bne 1b
            ldr r9, [r0, #0x50]
            b .
            "
        ),
        2_000,
    );
    assert_eq!(both(&mcu, 3), [VLD; 2], "both are full");
    assert_eq!(both(&mcu, 4), [VLD | WOF; 2]);
    let words = [0, 1].map(|core| r(&mcu, core)[5..9].to_vec());
    assert_eq!(words, [[0x11, 0x12, 0x13, 0x14], [1, 2, 3, 4]]);
    assert_eq!(both(&mcu, 9), [RDY | WOF; 2], "both are empty");
}

/// Section 3.1.5: the FIFO's interrupt "is a core-local interrupt, mapped to
/// the same IRQ number on each core (SIO_IRQ_FIFO, interrupt number 25)". "It
/// is not possible to interrupt on the opposite core's FIFO".
#[test]
fn a_word_in_a_fifo_requests_an_interrupt_of_the_reader_alone() {
    // NVIC_ISPR0 and NVIC_ISPR1.
    let pending = thumb!(
        "
        movs r2, #200
    1:  subs r2, #1
        bne 1b
        ldr r0, =0xE000E200
        ldr r1, [r0]
        ldr r2, [r0, #4]
        b .
        "
    );
    let mut mcu = arms(pending, 10);
    mcu.write(SIO + 0x54, Word, 1).unwrap();
    mcu.run(2_000).unwrap();
    assert_eq!([both(&mcu, 1), both(&mcu, 2)], [[0, 1 << 25], [0; 2]]);

    // Section 3.2: so are those of the GPIOs. PROC1_INTF0 and PROC0_INTF0 force
    // that of GPIO0, number 21 (table 95).
    for (register, requested) in [(0x2A8, [0, 1 << 21]), (0x260, [1 << 21, 0])] {
        let mut mcu = arms(pending, 10);
        mcu.write(IO_BANK0 + register, Word, 1).unwrap();
        mcu.run(2_000).unwrap();
        assert_eq!([both(&mcu, 1), both(&mcu, 2)], [requested, [0; 2]], "{register:#x}");
    }
}

/// Tables 782 and 869: core 1's summaries of its pins' Secure interrupts.
#[test]
fn core_1_has_a_summary_of_its_pins_interrupts() {
    let mut mcu = arms(thumb!("b ."), 10);
    // PROC1_INTF1, for GPIO9.
    mcu.write(IO_BANK0 + 0x2AC, Word, 1 << 4).unwrap();
    let read = [0x200, 0x210, 0x214, 0x218, 0x21C].map(|at| mcu.read(IO_BANK0 + at, Word));
    assert_eq!(read, [Ok(0), Ok(1 << 9), Ok(0), Ok(0), Ok(0)]);
    // INTF of IO_QSPI, for SS: bits 15 to 12.
    const IO_QSPI: u32 = 0x4003_0000;
    mcu.write(RESETS + CLR, Word, 1 << 7).unwrap();
    mcu.write(IO_QSPI + 0x22C, Word, 1 << 12).unwrap();
    let read = [0x200, 0x208, 0x20C].map(|at| mcu.read(IO_QSPI + at, Word));
    assert_eq!(read, [Ok(0), Ok(1 << 3), Ok(0)]);
}

// ---- the NMI, and the RCPs ----

const FAIL: u32 = SRAM + 0x2000;

/// Section 3.2.1: "The NMI mask registers are core-local, so each core can have
/// a different combination of interrupts routed to its NMI input."
#[test]
fn each_core_has_its_own_nmi_mask() {
    let mut mcu = arms(
        thumb!(
            "
            ldr r0, =0xE000ED08
            ldr r1, =vectors
            str r1, [r0]
            ldr r0, =0xE0080000
            ldr r1, =0xD0000000
            ldr r2, [r1]
            mov r3, #(1 << 25)
            cbnz r2, 1f
            mov r3, #(1 << 21)
        1:  str r3, [r0]
            ldr r4, [r0]
            b .
            .p2align 9
        vectors:
            .word 0x20008000, 0, nmi + 1
            .thumb_func
        nmi:
            mrs r5, IPSR
            b .
            "
        ),
        200,
    );
    assert_eq!(both(&mcu, 4), [1 << 21, 1 << 25]);
    // A word for core 1, whose interrupt 25 only it takes as an NMI.
    mcu.write(SIO + 0x54, Word, 1).unwrap();
    mcu.run(200).unwrap();
    assert_eq!(both(&mcu, 5), [0, 2]);
}

/// Core 0 writes both salts and core 1 waits for its own. Then core 1 sleeps,
/// and core 0 waits for the word at [`FAIL`] and asserts something false. r5 is
/// set in an NMI.
const SALTS: &[u8] = thumb!(
    "
    ldr r0, =0xE000ED88
    mov r1, #0xC000
    str r1, [r0]
    dsb
    isb
    ldr r0, =0xE000ED08
    ldr r1, =vectors
    str r1, [r0]
    ldr r0, =0xD0000000
    ldr r1, [r0]
    mrc p7, #1, r2, c0, c0, #0      @ rcp_canary_status
    cbnz r1, 1f
    movs r1, #50
2:  subs r1, #1
    bne 2b
    mcrr p7, #8, r0, r1, c0         @ rcp_salt_core0
    mcrr p7, #8, r0, r1, c1         @ rcp_salt_core1
    sev
    mrc p7, #1, r3, c0, c0, #0
    ldr r7, =0x20002000
3:  ldr r6, [r7]
    cmp r6, #0
    beq 3b
    mcr2 p7, #2, r6, c0, c0, #0     @ rcp_btrue
    b .
1:  wfe
    mrc p7, #1, r3, c0, c0, #0
    cmp r3, r2
    beq 1b
4:  wfi
    b 4b
    .p2align 9
vectors:
    .word 0x20008000, 0, nmi + 1
    .thumb_func
nmi:
    mrs r5, IPSR
    b .
    "
);

/// Section 3.6.3.1: "Core 0's coprocessor port writes the salt registers for
/// both cores' RCP instances".
#[test]
fn core_0_writes_the_salts_of_both_cores() {
    let mcu = arms(SALTS, 2_000);
    assert_eq!([both(&mcu, 2), both(&mcu, 3)], [[INVALID; 2], [VALID; 2]]);
    assert_eq!(both(&mcu, 5), [0, 0]);
}

/// Section 3.6.3.4: "an RCP fault on core 0 always triggers a fault on core 1",
/// whose NMI "asserts when the fault register is set", and "remains set until
/// the core resets". It wakes a core that sleeps.
#[test]
fn an_rcp_fault_of_core_0_is_an_nmi_of_both_cores() {
    let mut mcu = arms(SALTS, 2_000);
    mcu.sim.allow(FindingKind::Assertion);
    mcu.write(FAIL, Word, 1).unwrap();
    mcu.run(200).unwrap();
    assert_eq!(both(&mcu, 5), [2, 2]);
    assert_eq!(mcu.sim.findings().len(), 1);

    // A reset of core 1 ends its fault alone.
    core_1_reset(&mut mcu);
    assert_eq!(both(&mcu, 5), [2, 0]);
}

/// A fault is no event (sections 3.3 and 3.4): it does not wake a Hazard3 from
/// h3.block, which has no RCP.
#[test]
fn an_rcp_fault_does_not_unblock_a_hazard3() {
    let mut mcu = chip(Architecture::Arm);
    mcu.write(ARCHSEL, Word, 0b10).unwrap();
    mcu.write(PSM_FRCE_OFF, Word, PROC1).unwrap();
    mcu.load(&elf_parse(SALTS, EM_ARM).unwrap()).unwrap();
    let blocks = riscv!(
        "
        slt x0, x0, x0      # h3.block, until the SEV of core 0
        li a0, 1
        slt x0, x0, x0
        li a0, 2
        j .
        "
    );
    mcu.load(&elf_parse(blocks, EM_RISCV).unwrap()).unwrap();
    mcu.write(PSM_FRCE_OFF, Word, 0).unwrap();
    mcu.sim.allow(FindingKind::Assertion);
    mcu.run(2_000).unwrap();
    assert_eq!(x(&mcu, 1, 10), 1);
    mcu.write(FAIL, Word, 1).unwrap();
    mcu.run(200).unwrap();
    assert_eq!([r(&mcu, 0)[5], x(&mcu, 1, 10)], [2, 1]);
}

/// A reset of the chip ends a fault that core 1 has not heard of, as it was
/// held in reset, and the next event is one.
#[test]
fn an_event_after_a_reset_of_the_chip_is_not_taken_for_a_fault() {
    let mut mcu = arms(SALTS, 2_000);
    mcu.sim.allow(FindingKind::Assertion);
    mcu.write(PSM_FRCE_OFF, Word, PROC1).unwrap();
    mcu.write(FAIL, Word, 1).unwrap();
    mcu.run(200).unwrap();
    assert_eq!(mcu.sim.findings().len(), 1);
    mcu.write(FAIL, Word, 0).unwrap();
    mcu.reset(microsim_core::peripheral::Reset::External).unwrap();
    mcu.run(2_000).unwrap();
    assert_eq!([both(&mcu, 3), both(&mcu, 5)], [[VALID; 2], [0; 2]]);
}

/// The finding that stops the run names the instruction, whichever core it is
/// of.
#[test]
fn an_rcp_fault_of_either_core_is_a_finding() {
    let mut mcu = arms(SALTS, 2_000);
    mcu.write(FAIL, Word, 1).unwrap();
    let ComponentFault::Finding { kind, by, .. } = fault(mcu.run(200)) else { panic!("none") };
    assert_eq!((kind, by), (FindingKind::Assertion, "rcp_btrue"));
}

/// The datasheet does not say that a salt outlasts a reset of its core. The
/// boot ROM has core 1 wait for its salt after every reset, while core 0 writes
/// the two only as the chip starts. The Pico SDK's `multicore_reset_core1`
/// resets core 1 alone and waits for the ROM to report it.
#[test]
fn a_salt_outlasts_the_reset_of_its_core_and_not_that_of_the_chip() {
    let mut mcu = arms(SALTS, 2_000);
    core_1_reset(&mut mcu);
    assert_eq!(r(&mcu, 1)[2], VALID);
    mcu.reset(microsim_core::peripheral::Reset::External).unwrap();
    mcu.run(2_000).unwrap();
    assert_eq!(both(&mcu, 2), [INVALID; 2]);
}

/// Section 3.6.3.1: "When core 0 is switched to RISC-V architecture and core 1
/// is Arm, the core 1 salt register is forcibly marked as valid".
#[test]
fn the_salt_of_an_arm_core_1_is_valid_if_core_0_is_risc_v() {
    let mut mcu = chip(Architecture::RiscV);
    mcu.load(&elf_parse(riscv!("j ."), EM_RISCV).unwrap()).unwrap();
    mcu.load(&elf_parse(SALTS, EM_ARM).unwrap()).unwrap();
    mcu.write(ARCHSEL, Word, 0b01).unwrap();
    core_1_reset(&mut mcu);
    assert_eq!(mcu.core(0).architecture(), Architecture::RiscV);
    assert_eq!(r(&mcu, 1)[2], VALID);
}
