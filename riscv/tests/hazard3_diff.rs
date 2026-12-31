//! Differential tests against Hazard3's RTL: the core and the RTL run the
//! same firmware, and the registers and cycles must agree after every
//! instruction.
//!
//! The RTL runs in Verilator, configured as the RP2350 has it, with memory
//! that never stalls. These need the tracer in `tools/hazard3-trace` (see
//! its Makefile), so they are ignored by default. `nix develop` builds it
//! and sets `HAZARD3_TRACE`. Run them with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.

use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use microsim_asm::riscv_asm;
use microsim_core::ComponentFault;
use microsim_loader::{EM_RISCV, Segment, elf_parse};
use microsim_riscv::Size;
use microsim_riscv::hazard3::bare::{FLASH_BASE, FLASH_SIZE, Machine, RAM_BASE, RAM_SIZE};

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

fn tracer() -> PathBuf {
    let path = match std::env::var_os("HAZARD3_TRACE") {
        Some(path) => PathBuf::from(path),
        None => Path::new(ROOT).join("../tools/hazard3-trace/hazard3-trace"),
    };
    assert!(
        path.exists(),
        "{} not found; run `make -C tools/hazard3-trace` in the repository root",
        path.display()
    );
    path
}

/// Run a flash image on the RTL and on the bare machine side by side.
///
/// Returns the number of instructions compared.
fn compare(name: &str, image: &[u8]) -> u64 {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("hazard3-{name}.bin"));
    std::fs::write(&path, image).unwrap();
    let mut machine = Machine::new();
    machine.load(&[Segment { addr: FLASH_BASE, data: image.to_vec() }]).unwrap();
    machine.reset();
    // The RTL takes an illegal instruction as a trap, and so does the
    // model then.
    machine.allow_illegal = true;

    let mut child = Command::new(tracer())
        .arg(&path)
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()
        .unwrap();
    let mut trace = BufReader::with_capacity(1 << 20, child.stdout.take().unwrap());

    let mut steps = 0u64;
    loop {
        let mut tag = [0u8; 1];
        trace.read_exact(&mut tag).unwrap_or_else(|e| panic!("{name}: trace ended early: {e}"));
        let mut word = || {
            let mut bytes = [0u8; 4];
            trace.read_exact(&mut bytes).unwrap();
            u32::from_le_bytes(bytes)
        };
        match tag[0] {
            1 => {}
            2 => break,
            3 => {
                let addr = word();
                let pc = machine.cpu.pc;
                panic!(
                    "{name}: step {steps}: the RTL wrote {addr:#010x}, in flash, at or after {pc:#010x}"
                );
            }
            // The RTL locked up after it finished the instruction at pc, whose
            // record never came. The model must run that one, and then lock
            // up too.
            4 => {
                let pc = word();
                assert_eq!(machine.cpu.pc, pc, "{name}: step {steps}: the RTL locked up elsewhere");
                let ran = machine.step();
                let next = machine.cpu.pc;
                match machine.step() {
                    Err(ComponentFault::Lockup { .. }) if ran.is_ok() => {
                        assert!(child.wait().unwrap().success());
                        return steps;
                    }
                    other => panic!(
                        "{name}: step {steps}: the RTL locked up after {pc:#010x}, but microsim \
                         ran it with {ran:?} and {next:#010x} with {other:?}"
                    ),
                }
            }
            _ => panic!("{name}: corrupt trace"),
        }
        let pc = word();
        let mut want = [0; 32];
        want[1..].iter_mut().for_each(|x| *x = word());
        let want_cycles = word();

        check_step(name, steps, &mut machine, pc, &want, want_cycles);
        steps += 1;
    }

    let mut ram = vec![0u8; RAM_SIZE as usize];
    trace.read_exact(&mut ram).unwrap();
    for (i, &want) in ram.iter().enumerate() {
        let addr = RAM_BASE + i as u32;
        assert_eq!(
            machine.mem.peek(addr, Size::Byte),
            Some(u32::from(want)),
            "{name}: RAM differs at {addr:#010x} after {steps} steps"
        );
    }
    assert!(child.wait().unwrap().success());
    steps
}

/// Run the instruction that the RTL's record of step `steps` is of, and check
/// that it ends with the registers `want` after `want_cycles` cycles.
fn check_step(
    name: &str,
    steps: u64,
    machine: &mut Machine,
    pc: u32,
    want: &[u32; 32],
    want_cycles: u32,
) {
    assert_eq!(
        machine.cpu.pc, pc,
        "{name}: step {steps}: the RTL ran the instruction at {pc:#010x} instead"
    );
    let opcode = machine.mem.peek(pc, Size::Word).unwrap_or(0);
    let before = registers(machine);
    let mut cycles = machine.step().unwrap_or_else(|fault| {
        panic!("{name}: step {steps}: {opcode:#010x} at {pc:#010x} faulted: {fault}")
    });
    // The RTL's record of an instruction runs on to the next one that
    // finishes, through any interrupt it takes on the way.
    while machine.cpu.interrupt_pending() {
        cycles += machine.step().unwrap();
    }
    let got = registers(machine);
    if got != *want {
        let differ: Vec<String> = (1..32)
            .filter(|&n| got[n] != want[n])
            .map(|n| format!("x{n}: microsim {:#010x}, RTL {:#010x}", got[n], want[n]))
            .collect();
        panic!(
            "{name}: step {steps}: {opcode:#010x} at {pc:#010x} disagrees\n{}\nbefore: {before:08x?}",
            differ.join("\n")
        );
    }
    assert_eq!(
        cycles, want_cycles,
        "{name}: step {steps}: {opcode:#010x} at {pc:#010x} takes another number of cycles"
    );
}

fn registers(machine: &Machine) -> [u32; 32] {
    std::array::from_fn(|n| machine.cpu.x(n))
}

/// The flash image of an ELF file.
fn flash_image(elf: &[u8]) -> Vec<u8> {
    let mut image = vec![0xFF; FLASH_SIZE as usize];
    for segment in elf_parse(elf, EM_RISCV).unwrap() {
        let start = (segment.addr - FLASH_BASE) as usize;
        image[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    image
}

#[test]
#[ignore = "needs the Hazard3 tracer"]
fn arithmetic_loads_and_branches_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        li a0, 5
        li a1, 7
        add a2, a0, a1
        mul a3, a2, a1
        div a4, a3, a0
        li t0, 0x20000000
        sw a4, 0(t0)
        lw a5, 0(t0)
        addi a5, a5, 1
        li t1, 3
    1:  addi t1, t1, -1
        bnez t1, 1b
        lr.w t2, (t0)
        sc.w t3, a5, (t0)
        lr.w t2, (t0)
        sw a5, 4(t0)
        sc.w t3, a0, (t0)
        j .
        "
    );
    assert!(compare("arith", &flash_image(elf)) > 15);
}

/// Exceptions, each skipped by its handler, and the CSRs the handler
/// reads, minstret among them.
///
/// The handler returns to 16-bit and to misaligned 32-bit instructions.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn exceptions_and_their_returns_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        la t0, handler
        csrw mtvec, t0
        csrw mcountinhibit, zero
        li s0, 0x20000800
        ecall
        c.nop
        ebreak
        lw a0, 1(s0)
        sh a0, 3(s0)
        c.nop
        lw a0, 2(s0)
        lw a5, 0(s0)
        lw a0, 1(a5)
        .2byte 0
        addi a4, s0, 2
        amoadd.w a0, a0, (a4)
        lr.w a0, (a4)
        csrr a0, mcycle
        j .
        .balign 4
    handler:
        csrr t1, mcause
        csrr t2, mepc
        csrr t3, mstatus
        csrr t5, minstret
        add a1, a1, t5
        add a2, a2, t1
        xor a3, a3, t3
        lhu t4, 0(t2)
        andi t4, t4, 3
        addi t2, t2, 2
        addi t4, t4, -3
        bnez t4, 1f
        addi t2, t2, 2
    1:  csrw mepc, t2
        mret
        "
    );
    assert!(compare("exceptions", &flash_image(elf)) > 50);
}

/// Loads and stores outside memory, each with another instruction behind it
/// for the trap to squash: one that waits for the load, a jump, a store, a
/// division and exclusive accesses among them.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn bus_errors_of_loads_and_stores_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        la t0, handler
        csrw mtvec, t0
        csrw mcountinhibit, zero
        li s0, 0x40000000
        li s1, 0x20000000
        la s2, 9f

        .macro after access:vararg
        .irp next, \"nop\", \"c.nop\", \"addi a1, a0, 1\", \"j 9f\", \"bnez a0, 9f\", \"beqz zero, 9f\", \"jr s2\", \"jr s0\", \"jalr s0\", \"sw a2, 4(s1)\", \"sw a0, 8(s1)\", \"lw a3, 0(s0)\", \"divu a3, a3, a2\", \"lr.w a3, (s1)\", \"sc.w a3, a2, (s1)\", \"amoadd.w a3, a2, (s1)\", \"ecall\", \"fence.i\", \"csrw mscratch, a2\", \".2byte 0\", \"lw a3, 1(s1)\", \"cm.push {ra}, -16\", \"cm.mva01s s0, s1\"
        .balign 4
        la s11, 8f
        \\access
        \\next
        nop
        nop
    8:
        .balign 4
        la s11, 8f
        c.nop
        \\access
        \\next
        nop
        nop
    8:
        .endr
        .endm

        after lw a0, 0(s0)
        after lbu a0, 1(s0)
        after sw a2, 0(s0)
        after sb a2, 3(s0)
        after c.lw a0, 0(s0)
        after ecall
        after lw a0, 1(s0)
        after lr.w a0, (s0)
        after amoadd.w a0, a2, (s2)
        after amoadd.w a0, a2, (s0)
        lr.w a0, (s1)
        after sc.w a0, a2, (s0)
    9:  j .

        .balign 4
    handler:
        csrr t1, mcause
        csrr t2, mepc
        csrr t3, mstatus
        csrr t4, minstret
        csrr t5, mcycle
        csrw mepc, s11
        lr.w a4, (s1)
        mret
        "
    );
    assert!(compare("bus-errors", &flash_image(elf)) > 3000);
}

/// Pushes and pops that run off the end or the start of RAM, at each of
/// their registers.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn bus_errors_of_zcmp_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        la t0, handler
        csrw mtvec, t0
        csrw mcountinhibit, zero
        li s8, 0x20000000
        li s9, 0x20010000

        .macro each wild, op, args:vararg
        .irp offset, -56, -52, -48, -44, -40, -36, -32, -28, -24, -20, -16, -12, -8, -4, 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56
        la t6, 8f
        mv ra, t6
        mv a6, t6
        .if \\wild
        li a6, 0x40000000
        .endif
        jal t5, fill
        addi sp, s8, \\offset
        \\op \\args
        c.nop
    8:  la t6, 8f
        mv ra, t6
        mv a6, t6
        .if \\wild
        li a6, 0x40000000
        .endif
        jal t5, fill
        addi sp, s9, \\offset
        \\op \\args
        addi a1, a1, 1
    8:
        .endr
        .endm

        each 0, cm.push, {ra}, -16
        each 0, cm.push, {ra, s0-s4}, -32
        each 0, cm.pop, {ra}, 16
        each 0, cm.pop, {ra, s0}, 16
        each 0, cm.pop, {ra, s0-s4}, 32
        each 1, cm.popret, {ra}, 16
        each 1, cm.popret, {ra, s0}, 16
        each 1, cm.popret, {ra, s0-s4}, 32
        each 1, cm.popretz, {ra, s0}, 16
        each 0, cm.popret, {ra}, 16
        each 0, cm.popret, {ra, s0}, 16
        each 0, cm.popret, {ra, s0-s4}, 32
        each 0, cm.popretz, {ra}, 16
        each 0, cm.popretz, {ra, s0-s4}, 32
        j .

        # Fill both ends of RAM with the address in a6, which a cm.popret loads
        # into ra.
    fill:
        mv a2, s8
        addi a3, s9, -128
        li a4, 32
    1:  sw a6, 0(a2)
        sw a6, 0(a3)
        addi a2, a2, 4
        addi a3, a3, 4
        addi a4, a4, -1
        bnez a4, 1b
        jr t5

        .balign 4
    handler:
        csrr t1, mcause
        csrr t2, mepc
        csrr t3, minstret
        csrr t4, mcycle
        csrw mepc, t6
        mret
        "
    );
    assert!(compare("zcmp-bus-errors", &flash_image(elf)) > 3000);
}

/// Jumps out of memory, code that runs off the end of flash and of RAM, and
/// code just before the end that jumps away while the frontend fetches on
/// past it.
#[test]
#[ignore = "needs the Hazard3 tracer"]
#[expect(clippy::too_many_lines, reason = "one program")]
fn bus_errors_of_fetches_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        la t0, handler
        csrw mtvec, t0
        csrw mcountinhibit, zero
        li s1, 0x20010000
        li s2, 0x1800

        .macro wild target
        la ra, 8f
        li a5, \\target
        jr a5
    8:
        .endm
        wild 0x40000000
        wild 0x40000002
        wild 0x4000fffe

        # Copy up to 24 bytes of code to the end of RAM, and run it from each
        # of its halfwords.
        .macro at_end code
        la a0, 6f
        la a1, 7f
        sub a2, a1, a0
        sub a3, s1, a2
        mv a5, a3
    5:  lhu a4, 0(a0)
        sh a4, 0(a3)
        addi a0, a0, 2
        addi a3, a3, 2
        bltu a0, a1, 5b
        fence.i
        la ra, 8f
        li s0, 3
        csrw mepc, ra
        csrs mstatus, s2
        jr a5
        .balign 4
    6:  \\code
    7:
        .balign 4
    8:
        .endm

        at_end \"nop\"
        at_end \"c.nop\"
        at_end \"c.nop; c.nop\"
        at_end \"c.nop; c.nop; c.nop\"
        at_end \"nop; c.nop; nop\"
        at_end \"nop; nop; nop; nop\"
        at_end \"ret\"
        at_end \"jr ra; c.nop\"
        at_end \"c.nop; ret\"
        at_end \"c.nop; c.nop; ret\"
        at_end \"nop; ret\"
        at_end \"nop; nop; jr ra\"
        at_end \"nop; jr ra; c.nop\"
        at_end \".2byte 0x0513\"
        at_end \"c.nop; .2byte 0x0513\"
        at_end \"jalr s6, ra\"
        at_end \"mret\"
        at_end \"c.nop; mret\"
        at_end \"ecall\"
        at_end \"c.nop; ecall\"
        at_end \"c.ebreak\"
        at_end \"slt x0, x0, x1; slt x0, x0, x0; ret\"
        at_end \"fence.i; ret\"
        at_end \"divu a0, a0, s0; ret\"
        at_end \"lw a0, 0(s1); ret\"
        at_end \"lw a0, 0(s1); nop; ret\"
        at_end \"lw a0, 0(s1); jr ra\"
        at_end \"c.nop; lw a0, 0(s1); jr ra\"
        at_end \"sw a0, 0(s1); c.nop\"
        at_end \"sw a0, 0(s1); c.nop; c.nop\"
        at_end \"amoadd.w a0, a0, (s1); ret\"
        at_end \"addi s0, s0, -1; bnez s0, .-4; ret\"
        at_end \"c.addi s0, -1; c.bnez s0, .-2; ret\"
        at_end \"c.addi s0, -1; bnez s0, .-2; ret\"
        at_end \"c.nop; c.addi s0, -1; bnez s0, .-2; ret\"
        at_end \"c.nop; addi s0, s0, -1; bnez s0, .-4; c.jr ra\"
        j .

        .balign 4
    handler:
        csrr t1, mcause
        csrr t2, mepc
        csrr t3, minstret
        csrr t4, mcycle
        csrw mepc, ra
        mret
        "
    );
    assert!(compare("fetch-bus-errors", &flash_image(elf)) > 1000);
}

/// Exceptions of an instruction that the frontend has marked as a branch
/// predicted taken: one stored over the branch after the prediction was
/// made.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn exceptions_of_predicted_branches_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        .option norvc
        la t0, handler
        csrw mtvec, t0
        li s0, 0x20000100
        li s1, 0x40000000

        .macro over code
        la a1, template
        li a2, 5
        mv a3, s0
    1:  lw a4, 0(a1)
        sw a4, 0(a3)
        addi a1, a1, 4
        addi a3, a3, 4
        addi a2, a2, -1
        bnez a2, 1b
        fence.i
        li a0, 2
        la s11, 8f
        jalr s0
        lw a4, 6f
        sw a4, 8(s0)
        li a0, 5
        jalr s0
        j 8f
        .option push
        .option rvc
        .balign 4
    6:  \\code
        .option pop
    8:
        .endm

        over \"ecall\"
        over \"ebreak\"
        over \"lw a5, 0(s1)\"
        over \"sw a5, 0(s1)\"
        over \"lw a5, 1(s0)\"
        over \"amoadd.w a5, a5, (s1)\"
        over \".4byte 0xffffffff\"
        over \"c.lw a5, 0(s1); c.nop\"
        over \"c.ebreak; c.nop\"
        over \".2byte 0xb842; c.nop\"
        j .

        .balign 4
    template:
        addi a0, a0, -1
        beqz a0, 3f
        bgez a0, template
        nop
    3:  ret

        .balign 4
    handler:
        csrr t1, mcause
        csrr t2, mepc
        csrw mepc, s11
        mret
        "
    );
    assert!(compare("predicted-exceptions", &flash_image(elf)) > 100);
}

/// What minstret counts across an MRET, which riscv-arch-test expects to be the
/// CSRR before it and the MRET. Hazard3 counts one more.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn minstret_across_mret_runs_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        csrw mcountinhibit, zero
        li a3, 0x1800
        csrs mstatus, a3
        la a3, 1f
        csrw mepc, a3
        csrr a4, minstret
        mret
    1:  csrr t1, minstret
        sub a5, t1, a4

        la a3, 2f
        csrw mepc, a3
        csrs mstatus, a3
        li a3, 0x1800
        csrs mstatus, a3
        csrr a4, minstret
        mret
        nop
        nop
    2:  csrr t1, minstret
        sub a6, t1, a4
        j .
        "
    );
    compare("minstret-mret", &flash_image(elf));
    let mut machine = Machine::new();
    machine.load(&[Segment { addr: FLASH_BASE, data: flash_image(elf) }]).unwrap();
    machine.reset();
    machine.run(200).unwrap();
    assert_eq!((machine.cpu.x(15), machine.cpu.x(16)), (3, 3));
}

/// Loops whose timing depends on how the frontend fetches them: one of
/// misaligned 32-bit instructions, one followed by FENCE.I, which the
/// frontend decodes as it fetches ahead, an instruction stored over a
/// predicted branch, and a 32-bit instruction that overlaps a predicted
/// branch's first halfword, which jumps to itself for ever and so ends the
/// comparison.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn frontend_quirks_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        .option norvc
        li a0, 3
        .2byte 0x0001 # c.nop
    1:  addi a1, a1, 1
        addi a0, a0, -1
        bgez a0, 1b

        li a0, 3
    2:  addi a0, a0, -1
        bgez a0, 2b
        fence.i

        li s0, 0x20000100
        la t0, template
        lw t1, 0(t0)
        sw t1, 0(s0)
        lw t1, 4(t0)
        sw t1, 4(s0)
        lw t1, 8(t0)
        sw t1, 8(s0)
        lw t1, 12(t0)
        sw t1, 12(s0)
        lw t1, 16(t0)
        sw t1, 16(s0)
        li a0, 2
        jalr s0
        lw t1, 20(t0)
        sw t1, 8(s0)
        li a0, 5
        jalr s0

        li t2, -2
        jal overlap
        la t0, overlap + 2
        jalr t0
        j .

        .balign 4
    template:
        addi a0, a0, -1
        beqz a0, 3f
        bgez a0, template
        nop
    3:  ret
        addi a1, a1, 5

        .balign 4
        nop
    4:  bgez t2, 5f
    overlap:
        addi t2, t2, 1
        beq zero, zero, 4b
    5:  ret
        "
    );
    assert!(compare("frontend", &flash_image(elf)) > 50);
    // The loops of the core's unit tests, after FENCE.I and a no-op.
    let elf = riscv_asm!(
        march = "rv32i_zifencei",
        "
            li a0, 4
            nop
        1:  addi a0, a0, -1
            bgez a0, 1b
            fence.i
            li a0, 4
        2:  addi a0, a0, -1
            bgez a0, 2b
            nop
            j .
        "
    );
    assert!(compare("fence-i-after-a-loop", &flash_image(elf)) > 20);
}

/// Zcmp's pushes, pops and returns, called from and returning to 16-bit
/// and misaligned 32-bit instructions.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn zcmp_runs_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        li sp, 0x20001000
        li s0, 0x11
        li s1, 0x22
        li s2, 0x33
        li s11, 0xbb
        call 1f
        c.nop
        call 2f
        call 3f
        jal 4f
        cm.mvsa01 s1, s2
        cm.mva01s s0, s1
        csrr a5, mcycle
        j .
    1:  cm.push {ra}, -16
        li s0, 1
        cm.popret {ra}, 16
    2:  cm.push {ra, s0-s11}, -112
        li s11, 2
        lw a0, 0(sp)
        cm.popretz {ra, s0-s11}, 112
    3:  cm.push {ra, s0-s1}, -32
        lw s0, 4(sp)
        cm.pop {ra, s0-s1}, 32
        ret
    4:  cm.push {ra, s0}, -16
        cm.popretz {ra, s0}, 16
        "
    );
    assert!(compare("zcmp", &flash_image(elf)) > 20);
}

/// The CSRs a program reads and writes in machine mode: the trap CSRs,
/// the counters, either half of which a write leaves the other counting,
/// and Xh3irq's.
///
/// A read of mcycle counts the cycles the instruction waited for a load.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn csrs_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        csrr a0, mvendorid
        csrr a1, marchid
        csrr a2, mimpid
        csrr a3, mhartid
        csrr a4, mtvec
        csrr a5, mstatus
        li t0, -1
        csrrw a6, mscratch, t0
        csrrc a7, mscratch, a0
        csrrsi s2, mscratch, 3
        csrrw s3, mtvec, t0
        csrw mtvec, zero
        csrr s4, mtvec
        csrw mie, t0
        csrr s5, mie
        csrr s6, mip
        csrw mcountinhibit, t0
        csrr s7, mcountinhibit
        csrw mcountinhibit, zero
        csrr s8, mcycle
        csrr s9, minstret
        csrr s10, mcycleh
        csrw mcycle, t0
        csrr s11, mcycle
        csrr t1, mcycleh
        csrw 0xbe0, t0
        csrr t2, 0xbe0
        li t3, 0x10001
        csrw 0xbe0, t3
        csrr t4, 0xbe0
        csrw 0xbe3, t0
        csrr t5, 0xbe3
        csrr t6, 0xbe4
        csrr a0, 0xbe5
        csrr a1, 0xbf0
        csrrsi a2, 0xbf0, 4
        csrr a3, 0xbf0
        csrw mcycleh, t3
        csrr a4, mcycle
        csrr a5, mcycleh
        csrw minstreth, t3
        csrr a6, minstret
        csrr a7, minstreth
        li s0, 0x20000000
        lw t0, 0(s0)
        csrrs s2, mcycle, t0
        j .
        "
    );
    assert!(compare("csrs", &flash_image(elf)) > 30);
}

/// U-mode and the PMP: loads, stores, LR/SC, cm.push and cm.pop that the
/// PMP refuses, an AMO it allows, fetches without X and across a region's edge,
/// what U-mode may not do, an interrupt forced pending while U-mode runs with
/// mstatus.MIE clear, and then in M-mode PMPCFGM0, MPRV and the PMP's
/// registers.
///
/// The handler returns after a faulting instruction, or to ra after a
/// fetch fault, and moves on to M-mode at the ECALL.
#[test]
#[ignore = "needs the Hazard3 tracer"]
#[expect(clippy::too_many_lines, reason = "the test's program is inline")]
fn u_mode_and_the_pmp_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        la t0, handler
        csrw mtvec, t0
        csrw mcountinhibit, zero
        li s0, 0x20000800
        la t0, noexec
        srli t0, t0, 2
        ori t0, t0, 3
        csrw pmpaddr0, t0
        la t0, partial
        srli t0, t0, 2
        ori t0, t0, 3
        csrw pmpaddr1, t0
        li t0, 0x08000207
        csrw pmpaddr2, t0
        li t0, 0x08000213
        csrw pmpaddr3, t0
        li t0, 0x08000243
        csrw pmpaddr4, t0
        li t0, 0x1e1c1918
        csrw pmpcfg0, t0
        li t0, 0x18
        csrw pmpcfg1, t0
        csrwi mcounteren, 0b100
        li t0, 0x800
        csrs mie, t0
        li t0, 0x10000
        csrw 0xbe0, t0
        csrw 0xbe2, t0
        la t0, user
        csrw mepc, t0
        li t0, 0x200080
        csrw mstatus, t0
        mret
    user:
        lw a0, 0(s0)
        sw a0, 0(s0)
        lw a1, 0x40(s0)
        sw a1, 0x44(s0)
        lw a2, 0x100(s0)
        lw a2, -4(s0)
        lh a2, 0x3e(s0)
        lr.w a3, (s0)
        sc.w a4, a3, (s0)
        sc.w a4, a3, (s0)
        addi a5, s0, 0x40
        amoadd.w a3, a4, (a5)
        addi a5, s0, 0x100
        lr.w a3, (a5)
        li sp, 0x20000868
        cm.push {ra, s0-s2}, -16
        li sp, 0x20000850
        cm.push {ra, s0-s2}, -16
        cm.pop {ra, s0-s2}, 16
        mv s3, s0
        li sp, 0x20000858
        cm.pop {ra, s0-s2}, 16
        mv s0, s3
        jal ra, noexec
        jal ra, partial
        jal ra, edge
        csrr a0, mstatus
        csrr a0, cycle
        csrr a1, instret
        csrw instret, zero
        wfi
        mret
        ecall
    machine:
        lw a0, 0x100(s0)
        csrwi 0xbd0, 0x10
        lw a0, 0x100(s0)
        li t0, 0x1800
        csrc mstatus, t0
        li t0, 0x20000
        csrs mstatus, t0
        lw a0, -4(s0)
        lw a0, -4(s0)
        csrr a1, pmpaddr0
        csrr a2, pmpcfg0
        csrr a3, pmpaddr8
        csrr a4, pmpcfg2
        csrr a5, 0xbd0
        csrr s4, pmpaddr4
        li t0, 0x80
        csrs pmpcfg1, t0
        csrw pmpaddr4, zero
        csrr s5, pmpaddr4
        li t0, 0x0800
        csrs pmpcfg1, t0
        csrr s6, pmpcfg1
        csrw pmpaddr5, zero
        csrr s7, pmpaddr5
        csrr s8, pmpaddr11
        j .
        .balign 4
    handler:
        csrr t1, mcause
        csrr t2, mepc
        csrr t3, mstatus
        add a6, a6, t1
        xor a7, a7, t2
        xor s11, s11, t3
        bltz t1, irq
        li t4, 8
        beq t1, t4, machine
        li t4, 1
        bne t1, t4, skip
        csrw mepc, ra
        mret
    irq:
        li t4, 0x80
        csrc mstatus, t4
        mret
    skip:
        lhu t4, 0(t2)
        andi t4, t4, 3
        addi t2, t2, 2
        addi t4, t4, -3
        bnez t4, 1f
        addi t2, t2, 2
    1:  csrw mepc, t2
        mret
        .balign 32
    partial:
        .rept 15
        c.nop
        .endr
        .option push
        .option norvc
        addi a0, a0, 1
        .option pop
        ret
        .balign 32
        .space 28
    edge:
        c.nop
        c.nop
    noexec:
        ret
        "
    );
    assert!(compare("u-mode", &flash_image(elf)) > 100);
}

/// An AMO whose read or write the PMP refuses locks Hazard3 up: region 0
/// gives no permissions in the first program, and only R in the second.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn amos_the_pmp_refuses_lock_up_as_on_hazard3() {
    let read = riscv_asm!(
        "
            li t0, 0x080001ff
            csrw pmpaddr0, t0
            li t0, 0x18
            csrw pmpcfg0, t0
            csrwi 0xbd0, 1
            li s0, 0x20000000
            li a1, 1
            amoadd.w a2, a1, (s0)
            j .
            "
    );
    let write = riscv_asm!(
        "
            li t0, 0x080001ff
            csrw pmpaddr0, t0
            li t0, 0x1c
            csrw pmpcfg0, t0
            csrwi 0xbd0, 1
            li s0, 0x20000000
            li a1, 1
            amoadd.w a2, a1, (s0)
            j .
            "
    );
    assert!(compare("amo-read", &flash_image(read)) > 5);
    assert!(compare("amo-write", &flash_image(write)) > 5);
}

/// cm.push, cm.pop, cm.popret and cm.popretz that the PMP stops at their
/// first, a middle or their last store or load, with minstret read after
/// each.
///
/// Region 0 refuses 0x20000020 to 0x2000003f, region 1 allows the rest of
/// RAM, and PMPCFGM0 applies them to M-mode.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn zcmp_the_pmp_stops_runs_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x0800000b
        csrw pmpaddr0, t0
        li t0, 0x080001ff
        csrw pmpaddr1, t0
        li t0, 0x1e18
        csrw pmpcfg0, t0
        csrwi 0xbd0, 3
        csrw mcountinhibit, zero
        li sp, 0x20000024
        cm.push {ra, s0-s2}, -16
        csrr s4, minstret
        li sp, 0x20000030
        cm.push {ra, s0-s2}, -16
        csrr s5, minstret
        la ra, 1f
        li sp, 0x20000014
        cm.popret {ra, s0-s1}, 16
    1:  csrr s6, minstret
        li sp, 0x20000014
        cm.popretz {ra, s0-s1}, 16
        csrr s7, minstret
        li sp, 0x20000018
        cm.pop {ra, s0-s1}, 16
        csrr s8, minstret
        li sp, 0x20000014
        cm.pop {ra, s0-s1}, 16
        csrr s9, minstret
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        csrr t5, mcause
        add a7, a7, t6
        add a6, a6, t5
        addi t6, t6, 2
        csrw mepc, t6
        mret
        nop
        "
    );
    assert!(compare("zcmp-pmp", &flash_image(elf)) > 50);
}

/// A CSR instruction that a trap squashes counts in minstret, though it
/// would be illegal: in U-mode, mstatus after an illegal access to it, and
/// in M-mode, minstret after an illegal access to dcsr.
#[test]
#[ignore = "needs the Hazard3 tracer"]
fn squashed_csr_instructions_retire_as_on_hazard3() {
    for (name, elf) in [
        (
            "squashed-user",
            riscv_asm!(
                "
            la t0, handler
            csrw mtvec, t0
            csrw mcountinhibit, zero
            csrwi mcounteren, 0b100
            la t0, user
            csrw mepc, t0
            csrw mstatus, zero
            mret
        user:
            csrr a0, mstatus
            csrr a1, instret
            csrr a2, instret
            ecall
            .balign 4
        handler:
            csrr t1, mcause
            li t4, 8
            beq t1, t4, done
            csrr t2, mepc
            addi t2, t2, 4
            csrw mepc, t2
            mret
        done:
            j .
            "
            ),
        ),
        (
            "squashed-machine",
            riscv_asm!(
                "
            la t0, handler
            csrw mtvec, t0
            csrw mcountinhibit, zero
            la t0, user
            csrw mepc, t0
            li t0, 0x1800
            csrw mstatus, t0
            mret
        user:
            csrr a0, 0x7b0
            csrr a1, minstret
            csrr a2, minstret
            ecall
            .balign 4
        handler:
            csrr t1, mcause
            li t4, 11
            beq t1, t4, done
            csrr t2, mepc
            addi t2, t2, 4
            csrw mepc, t2
            mret
        done:
            j .
            "
            ),
        ),
    ] {
        assert!(compare(name, &flash_image(elf)) > 10, "{name}");
    }
}

/// Interrupts that an instruction makes ready: one enabled in mstatus or
/// mie, one forced pending in MEIFA, and one that MRET enables, each
/// reading minstret in the handler.
#[test]
#[ignore = "needs the Hazard3 tracer"]
#[expect(clippy::too_many_lines, reason = "a table of programs, each inline")]
fn interrupts_run_as_on_hazard3() {
    for (name, elf) in [
        (
            "mstatus",
            riscv_asm!(
                "
            la t0, handler
            csrw mtvec, t0
            csrw mcountinhibit, zero
            li t0, 0x800
            csrs mie, t0
            li t0, 0x10000
            csrw 0xbe0, t0
            csrw 0xbe2, t0
            nop
            csrsi mstatus, 8
            addi a0, a0, 1
            addi a0, a0, 1
            j .
            .balign 4
        handler:
            csrr a2, minstret
            csrw 0xbe2, zero
            addi a1, a1, 1
            j .
            "
            ),
        ),
        (
            "mie",
            riscv_asm!(
                "
            la t0, handler
            csrw mtvec, t0
            csrw mcountinhibit, zero
            li t0, 0x10000
            csrw 0xbe0, t0
            csrw 0xbe2, t0
            csrsi mstatus, 8
            li t0, 0x800
            nop
            csrs mie, t0
            addi a0, a0, 1
            addi a0, a0, 1
            j .
            .balign 4
        handler:
            csrr a2, minstret
            addi a1, a1, 1
            j .
            "
            ),
        ),
        (
            "force",
            riscv_asm!(
                "
            la t0, handler
            csrw mtvec, t0
            csrw mcountinhibit, zero
            li t0, 0x800
            csrs mie, t0
            li t0, 0x10000
            csrw 0xbe0, t0
            csrsi mstatus, 8
            nop
            csrw 0xbe2, t0
            addi a0, a0, 1
            addi a0, a0, 1
            addi a0, a0, 1
            addi a0, a0, 1
            j .
            .balign 4
        handler:
            csrr a2, minstret
            addi a1, a1, 1
            j .
            "
            ),
        ),
        (
            "mret",
            riscv_asm!(
                "
            la t0, handler
            csrw mtvec, t0
            csrw mcountinhibit, zero
            li t0, 0x800
            csrs mie, t0
            li t0, 0x10000
            csrw 0xbe0, t0
            csrw 0xbe2, t0
            la t0, target
            csrw mepc, t0
            li t0, 0x1880
            csrw mstatus, t0
            mret
        target:
            addi a0, a0, 1
            j .
            .balign 4
        handler:
            csrr a2, minstret
            addi a1, a1, 1
            j .
            "
            ),
        ),
    ] {
        assert!(compare(name, &flash_image(elf)) > 10, "{name}");
    }
}

/// Xh3power's hints where h3.block falls through: after h3.unblock, which
/// the RTL feeds back to the core as the RP2350 does, after a load and
/// compressed instructions, with an interrupt ready, taken or not, in
/// U-mode with mstatus.TW clear and set, and with msleep set.
///
/// The instruction after an h3.block waits a cycle, which a read of
/// mcycle counts.
#[test]
#[ignore = "needs the Hazard3 tracer"]
#[expect(clippy::too_many_lines, reason = "the test's program is inline")]
fn power_hints_run_as_on_hazard3() {
    let elf = riscv_asm!(
        "
        .macro h3.block
        slt x0, x0, x0
        .endm
        .macro h3.unblock
        slt x0, x0, x1
        .endm
        la t0, handler
        csrw mtvec, t0
        csrw mcountinhibit, zero
        li s0, 0x20000000
        h3.unblock
        h3.block
        h3.unblock
        nop
        h3.block
        h3.unblock
        lw a0, 0(s0)
        h3.block
        h3.unblock
        h3.unblock
        c.addi a0, 1
        h3.block
        j 1f
    1:  h3.unblock
        h3.block
        beqz zero, 1f
    1:  h3.unblock
        h3.block
        bnez zero, 1f
    1:  h3.unblock
        h3.block
        la t0, 1f
        h3.unblock
        h3.block
        jalr zero, 0(t0)
    1:  h3.unblock
        h3.block
        c.j 1f
    1:  h3.unblock
        h3.block
        lw a0, 0(s0)
        h3.unblock
        h3.block
        csrr a1, mcycle
        csrr a2, minstret
        li t0, 0x800
        csrs mie, t0
        li t0, 0x10000
        csrw 0xbe0, t0
        csrw 0xbe2, t0
        h3.block
        h3.block
        csrsi mstatus, 8
        h3.unblock
        h3.block
        csrwi 0xbf0, 3
        h3.unblock
        h3.block
        csrwi 0xbf0, 0
        csrw mstatus, zero
        li t0, 0x10000
        csrw 0xbe2, t0
        la t0, user
        csrw mepc, t0
        mret
    user:
        h3.unblock
        h3.block
        h3.block
        ecall
    tw:
        li t0, 0x200000
        csrw mstatus, t0
        la t0, user2
        csrw mepc, t0
        mret
    user2:
        h3.unblock
        h3.block
        ecall
    done:
        csrr a1, mcycle
        csrr a2, minstret
        j .
        .balign 4
    handler:
        csrr t1, mcause
        csrr t2, mepc
        add a6, a6, t1
        xor a7, a7, t2
        bltz t1, irq
        li t3, 2
        beq t1, t3, skip
        addi s1, s1, 1
        la t2, tw
        li t3, 1
        beq s1, t3, back
        la t2, done
        j back
    skip:
        addi t2, t2, 4
    back:
        li t3, 0x1800
        csrs mstatus, t3
        csrw mepc, t2
        mret
    irq:
        csrw 0xbe2, zero
        mret
        "
    );
    assert!(compare("power", &flash_image(elf)) > 60);
}

// ---- random instruction streams ----

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
    fn below(&mut self, n: u32) -> u32 {
        self.next() % n
    }
    fn pick<T: Copy>(&mut self, items: &[T]) -> T {
        items[self.below(items.len() as u32) as usize]
    }
    /// A register the program may overwrite.
    ///
    /// Not sp, which the stack instructions use, nor s0, which holds the
    /// base of the scratch area.
    fn dest(&mut self) -> u32 {
        self.pick(&DEST)
    }
    /// A register to read: mostly one the program writes, so that results
    /// feed into what follows.
    fn src(&mut self) -> u32 {
        if self.below(4) == 0 { self.below(32) } else { self.dest() }
    }
    /// One of x9 to x15, which the compressed instructions with 3-bit
    /// register fields reach, as its field.
    fn dest_c(&mut self) -> u32 {
        1 + self.below(7)
    }
}

const DEST: [u32; 13] = [1, 3, 4, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15];
const SP: u32 = 2;
const S0: u32 = 8;

/// The base of the scratch area in RAM that loads, stores and atomics
/// use, in s0.
///
/// Offsets reach 2 KiB either side.
const BASE: u32 = 0x2000_0800;
/// The stack pointer at the start, in the middle of RAM.
const STACK: u32 = RAM_BASE + RAM_SIZE / 2;

/// The register-register and register-immediate instructions of the
/// RP2350's Hazard3, as `hazard3/hdl/rv_opcodes.vh` at 86fc4e3 gives their
/// encodings: bits that are `?` are operands.
const ALU: [&str; 66] = [
    "0000000??????????000?????0110011", // add
    "0100000??????????000?????0110011", // sub
    "0000000??????????001?????0110011", // sll
    "0000000??????????010?????0110011", // slt
    "0000000??????????011?????0110011", // sltu
    "0000000??????????100?????0110011", // xor
    "0000000??????????101?????0110011", // srl
    "0100000??????????101?????0110011", // sra
    "0000000??????????110?????0110011", // or
    "0000000??????????111?????0110011", // and
    "?????????????????000?????0010011", // addi
    "?????????????????010?????0010011", // slti
    "?????????????????011?????0010011", // sltiu
    "?????????????????100?????0010011", // xori
    "?????????????????110?????0010011", // ori
    "?????????????????111?????0010011", // andi
    "0000000??????????001?????0010011", // slli
    "0000000??????????101?????0010011", // srli
    "0100000??????????101?????0010011", // srai
    "?????????????????????????0110111", // lui
    "?????????????????????????0010111", // auipc
    "0000001??????????000?????0110011", // mul
    "0000001??????????001?????0110011", // mulh
    "0000001??????????010?????0110011", // mulhsu
    "0000001??????????011?????0110011", // mulhu
    "0000001??????????100?????0110011", // div
    "0000001??????????101?????0110011", // divu
    "0000001??????????110?????0110011", // rem
    "0000001??????????111?????0110011", // remu
    "0010000??????????010?????0110011", // sh1add
    "0010000??????????100?????0110011", // sh2add
    "0010000??????????110?????0110011", // sh3add
    "0100000??????????111?????0110011", // andn
    "0100000??????????110?????0110011", // orn
    "0100000??????????100?????0110011", // xnor
    "011000000000?????001?????0010011", // clz
    "011000000001?????001?????0010011", // ctz
    "011000000010?????001?????0010011", // cpop
    "0000101??????????110?????0110011", // max
    "0000101??????????111?????0110011", // maxu
    "0000101??????????100?????0110011", // min
    "0000101??????????101?????0110011", // minu
    "011000000100?????001?????0010011", // sext.b
    "011000000101?????001?????0010011", // sext.h
    "000010000000?????100?????0110011", // zext.h
    "0110000??????????001?????0110011", // rol
    "0110000??????????101?????0110011", // ror
    "0110000??????????101?????0010011", // rori
    "001010000111?????101?????0010011", // orc.b
    "011010011000?????101?????0010011", // rev8
    "0100100??????????001?????0110011", // bclr
    "0100100??????????001?????0010011", // bclri
    "0100100??????????101?????0110011", // bext
    "0100100??????????101?????0010011", // bexti
    "0110100??????????001?????0110011", // binv
    "0110100??????????001?????0010011", // binvi
    "0010100??????????001?????0110011", // bset
    "0010100??????????001?????0010011", // bseti
    "0000100??????????100?????0110011", // pack
    "0000100??????????111?????0110011", // packh
    "011010000111?????101?????0010011", // brev8
    "000010001111?????101?????0010011", // unzip
    "000010001111?????001?????0010011", // zip
    "000???0??????????000?????0001011", // h3.bextm
    "000???0??????????100?????0001011", // h3.bextmi
    "0000000000000000000?000000001111", // fence of nothing, fence.i
];

/// An instruction of `pattern`, with random operands, rd from the
/// registers the program writes, and rs1 and rs2 mostly from them too.
fn alu(rng: &mut Rng, pattern: &str) -> u32 {
    let (mut mask, mut value) = (0u32, 0u32);
    for (i, bit) in pattern.bytes().rev().enumerate() {
        match bit {
            b'0' => mask |= 1 << i,
            b'1' => (mask, value) = (mask | 1 << i, value | 1 << i),
            _ => {}
        }
    }
    let mut op = value | rng.next() << 1 & !mask;
    let free = |lsb: u32| mask >> lsb & 0x1F == 0;
    if free(7) {
        op = op & !(0x1F << 7) | rng.dest() << 7;
    }
    if free(15) {
        op = op & !(0x1F << 15) | rng.src() << 15;
    }
    // A register in rs2, not a shift amount or other immediate.
    let bextm = op & 0x7F == 0b0001011 && op >> 12 & 7 == 0;
    if free(20) && (op & 0x7F == 0b0110011 || bextm) {
        op = op & !(0x1F << 20) | rng.src() << 20;
    }
    op
}

fn i_type(imm: i32, rs1: u32, funct3: u32, rd: u32, opcode: u32) -> u32 {
    (imm as u32 & 0xFFF) << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode
}

fn s_type(imm: i32, rs2: u32, rs1: u32, funct3: u32) -> u32 {
    let imm = imm as u32;
    (imm >> 5 & 0x7F) << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | (imm & 0x1F) << 7 | 0x23
}

fn b_type(offset: i32, rs2: u32, rs1: u32, funct3: u32) -> u32 {
    let imm = offset as u32;
    (imm >> 12 & 1) << 31
        | (imm >> 5 & 0x3F) << 25
        | rs2 << 20
        | rs1 << 15
        | funct3 << 12
        | (imm >> 1 & 0xF) << 8
        | (imm >> 11 & 1) << 7
        | 0x63
}

fn jal(offset: i32, rd: u32) -> u32 {
    let imm = offset as u32;
    (imm >> 20 & 1) << 31
        | (imm >> 1 & 0x3FF) << 21
        | (imm >> 11 & 1) << 20
        | (imm >> 12 & 0xFF) << 12
        | rd << 7
        | 0x6F
}

/// c.beqz or c.bnez, on x8 + `rs1`.
fn c_branch(offset: i32, rs1: u32, bnez: bool) -> u16 {
    let imm = offset as u32;
    let op = (0b110 | u32::from(bnez)) << 13
        | (imm >> 8 & 1) << 12
        | (imm >> 3 & 3) << 10
        | rs1 << 7
        | (imm >> 6 & 3) << 5
        | (imm >> 1 & 3) << 3
        | (imm >> 5 & 1) << 2
        | 0b01;
    op as u16
}

/// c.j, or c.jal if `link`.
fn c_jump(offset: i32, link: bool) -> u16 {
    let imm = offset as u32;
    let op = (if link { 0b001 } else { 0b101 }) << 13
        | (imm >> 11 & 1) << 12
        | (imm >> 4 & 1) << 11
        | (imm >> 8 & 3) << 9
        | (imm >> 10 & 1) << 8
        | (imm >> 6 & 1) << 7
        | (imm >> 7 & 1) << 6
        | (imm >> 1 & 7) << 3
        | (imm >> 5 & 1) << 2
        | 0b01;
    op as u16
}

/// The halfwords of a 32-bit instruction.
fn halves(op: u32) -> Vec<u16> {
    vec![op as u16, (op >> 16) as u16]
}

/// A register with any value, by LUI and ADDI.
fn li(rd: u32, value: u32) -> Vec<u16> {
    let low = (value << 20) as i32 >> 20;
    let high = value.wrapping_sub(low as u32);
    let mut code = halves(high | rd << 7 | 0x37);
    code.extend(halves(i_type(low, rd, 0, rd, 0x13)));
    code
}

enum Item {
    /// Instructions emitted as one unit, which branches never split.
    Code(Vec<u16>),
    /// A branch or jump over the next `skip` items.
    Forward { kind: Jump, skip: usize },
}

#[derive(Clone, Copy)]
enum Jump {
    /// A conditional branch, `funct3`, on two registers.
    Branch { funct3: u32, rs1: u32, rs2: u32 },
    /// c.beqz or c.bnez on x8 + `rs1`.
    BranchC { rs1: u32, bnez: bool },
    /// JAL, linking to `rd`.
    Jal { rd: u32 },
    /// c.j, or c.jal.
    JumpC { link: bool },
    /// AUIPC `via`, then JALR or c.jalr or c.jr through it, linking to `rd`.
    Jalr { via: u32, rd: u32, compressed: bool },
}

impl Jump {
    fn halfwords(self) -> usize {
        match self {
            Jump::Branch { .. } | Jump::Jal { .. } => 2,
            Jump::BranchC { .. } | Jump::JumpC { .. } => 1,
            Jump::Jalr { compressed: false, .. } => 4,
            // AUIPC, ADDI and the compressed jump.
            Jump::Jalr { compressed: true, .. } => 5,
        }
    }

    /// The code of the jump, `offset` bytes from its start to its target.
    fn encode(self, offset: i32) -> Vec<u16> {
        match self {
            Jump::Branch { funct3, rs1, rs2 } => halves(b_type(offset, rs2, rs1, funct3)),
            Jump::BranchC { rs1, bnez } => vec![c_branch(offset, rs1, bnez)],
            Jump::Jal { rd } => halves(jal(offset, rd)),
            Jump::JumpC { link } => vec![c_jump(offset, link)],
            Jump::Jalr { via, rd, compressed: false } => {
                let mut code = halves(via << 7 | 0x17);
                code.extend(halves(i_type(offset, via, 0, rd, 0x67)));
                code
            }
            Jump::Jalr { via, rd, compressed: true } => {
                let mut code = halves(via << 7 | 0x17);
                code.extend(halves(i_type(offset, via, 0, via, 0x13)));
                // c.jalr links to ra, c.jr to nothing.
                code.push((0x8002 | u32::from(rd != 0) << 12 | via << 7) as u16);
                code
            }
        }
    }
}

impl Item {
    /// Its length, without the c.nop an aligned item may need.
    fn halfwords(&self) -> usize {
        match self {
            Item::Code(code) => code.len(),
            Item::Forward { kind, .. } => kind.halfwords(),
        }
    }
}

/// A compressed instruction that computes, loads or stores.
fn compressed(rng: &mut Rng) -> u16 {
    let (rd, rs2) = (rng.dest(), rng.src());
    let (cd, cs) = (rng.dest_c(), rng.below(8));
    let imm6 = rng.below(64);
    let op = match rng.below(20) {
        // c.addi, c.li, c.slli.
        0 => (imm6 >> 5) << 12 | rd << 7 | (imm6 & 0x1F) << 2 | 0b01,
        1 => 0b010 << 13 | (imm6 >> 5) << 12 | rd << 7 | (imm6 & 0x1F) << 2 | 0b01,
        2 => rd << 7 | (1 + rng.below(31)) << 2 | 0b10,
        // c.lui, which may not be zero.
        3 => 0b011 << 13 | (imm6 >> 5) << 12 | rd << 7 | (imm6.max(1) & 0x1F) << 2 | 0b01,
        // c.srli, c.srai, c.andi.
        4 => 0b100 << 13 | cd << 7 | (1 + rng.below(31)) << 2 | 0b01,
        5 => 0b100 << 13 | 0b01 << 10 | cd << 7 | (1 + rng.below(31)) << 2 | 0b01,
        6 => 0b100 << 13 | (imm6 >> 5) << 12 | 0b10 << 10 | cd << 7 | (imm6 & 0x1F) << 2 | 0b01,
        // c.sub, c.xor, c.or, c.and, c.mul.
        7 => 0b100011 << 10 | cd << 7 | rng.below(4) << 5 | cs << 2 | 0b01,
        8 => 0b100111 << 10 | cd << 7 | 0b10 << 5 | cs << 2 | 0b01,
        // c.zext.b, c.sext.b, c.zext.h, c.sext.h, c.not.
        9 => 0b100111 << 10 | cd << 7 | (0b11000 | rng.pick(&[0, 1, 2, 3, 5])) << 2 | 0b01,
        // c.mv and c.add, with a register to read.
        10 => 0b1000 << 12 | rd << 7 | rs2.max(1) << 2 | 0b10,
        11 => 0b1001 << 12 | rd << 7 | rs2.max(1) << 2 | 0b10,
        // c.lw and c.sw through s0.
        12 => 0b010 << 13 | rng.below(8) << 10 | rng.below(4) << 5 | cd << 2,
        13 => 0b110 << 13 | rng.below(8) << 10 | rng.below(4) << 5 | cs << 2,
        // c.lbu, c.lhu, c.lh, c.sb and c.sh through s0.
        14 => 0b100000 << 10 | rng.below(4) << 5 | cd << 2,
        15 => 0b100001 << 10 | rng.below(4) << 5 | cd << 2,
        16 => 0b100010 << 10 | rng.below(4) << 5 | cs << 2,
        17 => 0b100011 << 10 | rng.below(2) << 5 | cs << 2,
        // c.lwsp and c.swsp.
        18 => 0b010 << 13 | (imm6 >> 5) << 12 | rd << 7 | (imm6 & 0x1F) << 2 | 0b10,
        _ => 0b110 << 13 | imm6 << 7 | rs2 << 2 | 0b10,
    };
    op as u16
}

/// One random instruction, or a short unit of them.
#[expect(clippy::too_many_lines, reason = "one match over the kinds of random instruction")]
fn random_item(rng: &mut Rng) -> Item {
    let one = |op: u32| Item::Code(halves(op));
    let (rd, rs1, rs2) = (rng.dest(), rng.src(), rng.src());
    match rng.below(100) {
        0..=39 => {
            let pattern = rng.pick(&ALU);
            one(alu(rng, pattern))
        }
        40..=54 => Item::Code(vec![compressed(rng)]),
        // Loads and stores, aligned, through s0.
        55..=59 => {
            let (funct3, size) = rng.pick(&[(0, 1), (1, 2), (2, 4), (4, 1), (5, 2)]);
            one(i_type((rng.below(4096) as i32 - 2048) & -size, S0, funct3, rd, 0x03))
        }
        60..=63 => {
            let funct3 = rng.below(3);
            one(s_type((rng.below(4096) as i32 - 2048) & -(1 << funct3), rs2, S0, funct3))
        }
        // LR.W, SC.W and the AMOs, through s0.
        64..=66 => {
            let funct5 = rng.pick(&[0b00010, 0b00011, 0, 1, 4, 8, 12, 16, 20, 24, 28]);
            let rs2 = if funct5 == 0b00010 { 0 } else { rs2 };
            one(funct5 << 27 | rng.below(4) << 25 | rs2 << 20 | S0 << 15 | 2 << 12 | rd << 7 | 0x2F)
        }
        // CSRs: mscratch, the counters and the IDs.
        67..=69 => {
            let csr =
                rng.pick(&[0x340, 0x340, 0xB00, 0xB02, 0xB80, 0xB82, 0xF11, 0xF12, 0xF13, 0xF14]);
            let funct3 = if csr == 0x340 { 1 + rng.below(3) + 4 * rng.below(2) } else { 2 };
            let source = if csr == 0x340 { rs1 } else { 0 };
            one(csr << 20 | source << 15 | funct3 << 12 | rd << 7 | 0x73)
        }
        // Branches and jumps forward.
        70..=79 => Item::Forward {
            kind: Jump::Branch { funct3: rng.pick(&[0, 1, 4, 5, 6, 7]), rs1, rs2 },
            skip: 1 + rng.below(3) as usize,
        },
        80..=81 => Item::Forward {
            kind: Jump::BranchC { rs1: rng.below(8), bnez: rng.below(2) == 0 },
            skip: 1 + rng.below(3) as usize,
        },
        82 => Item::Forward {
            kind: Jump::Jal { rd: rng.pick(&[0, rd]) },
            skip: rng.below(3) as usize,
        },
        83 => Item::Forward {
            kind: Jump::JumpC { link: rng.below(2) == 0 },
            skip: rng.below(3) as usize,
        },
        84..=85 => Item::Forward {
            kind: Jump::Jalr { via: rng.dest(), rd: rng.pick(&[0, 1, rd]), compressed: false },
            skip: rng.below(3) as usize,
        },
        86 => {
            // Not ra, which c.jalr links to.
            let via = rng.pick(&DEST[1..]);
            Item::Forward {
                kind: Jump::Jalr { via, rd: rng.pick(&[0, 1]), compressed: true },
                skip: rng.below(3) as usize,
            }
        }
        // A loop that counts down, which the branch predictor learns, of
        // 16-bit and 32-bit instructions at any alignment, with a 16-bit or
        // 32-bit count and branch.
        87..=91 => {
            let counter = rng.pick(&[9, 10, 11, 12, 13, 14, 15]);
            let mut code = halves(i_type(1 + rng.below(4) as i32, 0, 0, counter, 0x13));
            let start = code.len();
            for _ in 0..rng.below(4) {
                // The body may not change the counter.
                loop {
                    let body = match rng.below(2) {
                        0 => {
                            let pattern = rng.pick(&ALU);
                            halves(alu(rng, pattern))
                        }
                        _ => vec![compressed(rng)],
                    };
                    if !writes(&body, counter) {
                        code.extend(body);
                        break;
                    }
                }
            }
            match rng.below(2) {
                // c.addi counter, -1.
                0 => code.push((1 << 12 | counter << 7 | 0x1F << 2 | 0b01) as u16),
                _ => code.extend(halves(i_type(-1, counter, 0, counter, 0x13))),
            }
            let back = -2 * (code.len() - start) as i32;
            match rng.below(2) {
                0 => code.push(c_branch(back, counter - 8, true)),
                _ => code.extend(halves(b_type(back, 0, counter, 1))),
            }
            Item::Code(code)
        }
        // Zcmp: a push and the pop that undoes it, with some work between.
        92..=94 => {
            let rlist = 4 + rng.below(12);
            let spimm = rng.below(4);
            let mut code = vec![(0b10111000 << 8 | rlist << 4 | spimm << 2 | 0b10) as u16];
            // Nothing between may store, which could overwrite what the
            // pop restores.
            for _ in 0..rng.below(3) {
                code.push(loop {
                    let op = compressed(rng);
                    if op >> 13 != 0b110 && op >> 10 & 0b111110 != 0b100010 {
                        break op;
                    }
                });
            }
            code.push((0b10111010 << 8 | rlist << 4 | spimm << 2 | 0b10) as u16);
            Item::Code(code)
        }
        // cm.mva01s, and cm.mvsa01 into s1 and s2 to s7, not s0.
        95 => Item::Code(vec![(0xAC62 | rng.below(8) << 7 | rng.below(8) << 2) as u16]),
        96 => {
            let r1 = 1 + rng.below(7);
            let r2 = loop {
                let r2 = 1 + rng.below(7);
                if r2 != r1 {
                    break r2;
                }
            };
            Item::Code(vec![(0xAC22 | r1 << 7 | r2 << 2) as u16])
        }
        _ => Item::Code(vec![0x0001]), // c.nop
    }
}

/// Whether the instruction `code` may write register `reg`: for a 16-bit
/// one, whether any of its register fields names it.
fn writes(code: &[u16], reg: u32) -> bool {
    let low = u32::from(code[0]);
    if code.len() == 2 {
        low >> 7 & 0x1F == reg
    } else {
        low >> 7 & 0x1F == reg || 8 + (low >> 2 & 7) == reg || 8 + (low >> 7 & 7) == reg
    }
}

/// A random program as a flash image: a prologue that sets every register,
/// the random instructions, and a jump to itself at the end.
fn random_program(seed: u64, instructions: usize) -> Vec<u8> {
    let mut rng = Rng(seed);
    let mut code: Vec<u16> = Vec::new();
    // Let mcycle and minstret count.
    code.extend(halves(0x320 << 20 | 1 << 12 | 0x73));
    code.extend(li(S0, BASE));
    code.extend(li(SP, STACK));
    for rd in DEST.iter().copied().chain(16..32) {
        let value = match rng.below(8) {
            0 => rng.pick(&[0, 1, u32::MAX, 0x8000_0000, 0x7FFF_FFFF]),
            _ => rng.next() << 16 ^ rng.next(),
        };
        code.extend(li(rd, value));
    }

    let items: Vec<Item> = (0..instructions).map(|_| random_item(&mut rng)).collect();
    // Where each item starts, in halfwords, and where the code ends.
    let mut starts = vec![code.len()];
    for item in &items {
        starts.push(starts.last().unwrap() + item.halfwords());
    }
    for (i, item) in items.iter().enumerate() {
        match *item {
            Item::Code(ref halfwords) => code.extend(halfwords),
            // An indirect jump counts from its AUIPC.
            Item::Forward { kind, skip } => {
                let target = starts[(i + 1 + skip).min(items.len())];
                let offset = 2 * (target - starts[i]) as i32;
                code.extend(kind.encode(offset));
            }
        }
        assert_eq!(code.len(), starts[i + 1]);
    }
    code.extend(halves(0x6F));
    assert!(code.len() * 2 <= FLASH_SIZE as usize, "the program does not fit in flash");

    let mut image = vec![0xFF; FLASH_SIZE as usize];
    for (i, half) in code.iter().enumerate() {
        image[2 * i..2 * i + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

#[test]
#[ignore = "needs the Hazard3 tracer"]
fn random_programs_run_as_on_hazard3() {
    for seed in 1..=500 {
        compare(&format!("random-{seed}"), &random_program(seed, 2000));
    }
}

// ---- random encodings ----

/// Major opcodes whose instructions neither jump nor access memory, with
/// random bits in the rest: each either runs or is illegal.
///
/// OP, OP-IMM, MISC-MEM, custom-0 (Xh3bextm), LUI and AUIPC, and opcodes
/// the RP2350's Hazard3 has nothing in: those of floating point, vectors,
/// RV64 and the other custom spaces.
const ENCODING_OPCODES: [u32; 20] = [
    0x33, 0x33, 0x33, 0x13, 0x13, 0x13, 0x0F, 0x0F, 0x0B, 0x0B, 0x37, 0x17, 0x07, 0x27, 0x2B, 0x3B,
    0x1B, 0x53, 0x57, 0x7B,
];

/// A flash image of random 32-bit words in [`ENCODING_OPCODES`], each
/// skipped by the trap handler if it is illegal.
fn random_encodings(seed: u64, words: usize) -> Vec<u8> {
    let mut rng = Rng(seed);
    let elf = riscv_asm!(
        "
        la t0, handler
        csrw mtvec, t0
        j words
        .balign 4
    handler:
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
    words:
        "
    );
    let mut image = flash_image(elf);
    let start = image.iter().rposition(|&byte| byte != 0xFF).unwrap() + 1;
    let start = start.next_multiple_of(4);
    let mut words: Vec<u32> = (0..words)
        .map(|_| {
            let opcode = rng.pick(&ENCODING_OPCODES);
            let mut op = (rng.next() << 16 ^ rng.next()) & !0x7F | opcode;
            // Sparse: an encoding with few bits set is more likely to be a
            // valid one, or one just beside one.
            if rng.below(2) == 0 {
                op &= rng.next() << 16 ^ rng.next() | 0x7F;
            }
            // Not Xh3power's h3.block, which sleeps until an unblock signal
            // that may never come.
            if op == 0x0000_2033 { 0x13 } else { op }
        })
        .collect();
    words.push(0x6F);
    for (i, word) in words.iter().enumerate() {
        image[start + 4 * i..start + 4 * i + 4].copy_from_slice(&word.to_le_bytes());
    }
    image
}

#[test]
#[ignore = "needs the Hazard3 tracer"]
fn random_encodings_run_or_trap_as_on_hazard3() {
    for seed in 1..=500 {
        compare(&format!("encodings-{seed}"), &random_encodings(seed, 2000));
    }
}

/// A flash image of random 16-bit words that neither jump nor access
/// memory, or are illegal, each skipped by the trap handler if it is
/// illegal.
///
/// Those of c.addi4spn, c.addi, c.li, c.lui and c.addi16sp, the
/// arithmetic of quadrant 1 with Zcb's, c.slli, c.mv, c.add and c.ebreak,
/// and the floating-point loads and stores, which the RP2350's Hazard3
/// does not have.
fn random_compressed_encodings(seed: u64, halfwords: usize) -> Vec<u8> {
    let mut rng = Rng(seed);
    let elf = riscv_asm!(
        "
        la t0, handler
        csrw mtvec, t0
        li sp, 0x20008000
        j halfwords
        .balign 4
    handler:
        csrr t6, mepc
        lhu t5, 0(t6)
        andi t5, t5, 3
        addi t6, t6, 2
        addi t5, t5, -3
        bnez t5, 1f
        addi t6, t6, 2
    1:  csrw mepc, t6
        mret
    halfwords:
        "
    );
    let mut image = flash_image(elf);
    let start = image.iter().rposition(|&byte| byte != 0xFF).unwrap() + 1;
    let start = start.next_multiple_of(2);
    // Quadrant and funct3.
    let groups: [(u32, u32); 14] = [
        (0, 0),
        (0, 1),
        (0, 3),
        (0, 5),
        (0, 7),
        (1, 0),
        (1, 2),
        (1, 3),
        (1, 4),
        (2, 0),
        (2, 1),
        (2, 3),
        (2, 4),
        (2, 7),
    ];
    let mut code: Vec<u16> = (0..halfwords)
        .map(|_| {
            let (quadrant, funct3) = rng.pick(&groups);
            let mut op = rng.next() & 0x1FFC | funct3 << 13 | quadrant;
            // Not c.jr or c.jalr, which jump: c.mv or c.add with rs2 zero
            // and rd not.
            if quadrant == 2 && funct3 == 4 && op >> 2 & 0x1F == 0 && op >> 7 & 0x1F != 0 {
                op |= 1 << 2;
            }
            op as u16
        })
        .collect();
    code.extend([0xA001]);
    for (i, half) in code.iter().enumerate() {
        image[start + 2 * i..start + 2 * i + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

#[test]
#[ignore = "needs the Hazard3 tracer"]
fn random_compressed_encodings_run_or_trap_as_on_hazard3() {
    for seed in 1..=500 {
        compare(&format!("compressed-{seed}"), &random_compressed_encodings(seed, 2000));
    }
}

// ---- random memory protection ----

/// A CSR write from register rs1.
fn csrw(csr: u32, rs1: u32) -> Vec<u16> {
    halves(csr << 20 | rs1 << 15 | 0b001 << 12 | 0x73)
}

/// The register of an access's address, in [`random_pmp`]'s programs.
const T0: u32 = 5;
/// The register of the value an access stores.
const T1: u32 = 6;
/// What loads load into: neither the address and value registers, nor those
/// the handler uses.
const LOADED: [u32; 8] = [7, 9, 10, 11, 12, 13, 14, 15];

/// A random access in or near one of `regions`: a load, a store, or LR.W and
/// SC.W.
fn random_access(rng: &mut Rng, regions: &[(u32, u32)]) -> Vec<u16> {
    let mut code = Vec::new();
    let (base, size) = rng.pick(regions);
    // Near the region's start or end, or anywhere in it.
    let addr = match rng.below(3) {
        0 => base.wrapping_add(rng.below(16)).wrapping_sub(8),
        1 => (base + size).wrapping_add(rng.below(16)).wrapping_sub(8),
        _ => base + rng.below(size),
    };
    let addr = addr.clamp(RAM_BASE, RAM_BASE + RAM_SIZE - 4);
    let value = rng.next() << 16 ^ rng.next();
    code.extend(li(T1, value));
    match rng.below(8) {
        // LW, LH, LB and their unsigned forms, aligned.
        0..=2 => {
            let funct3 = rng.pick(&[0, 1, 2, 4, 5]);
            let addr = addr & !((1 << (funct3 & 3)) - 1);
            code.extend(li(T0, addr));
            code.extend(halves(i_type(0, T0, funct3, rng.pick(&LOADED), 0x03)));
        }
        // SW, SH and SB, aligned.
        3..=5 => {
            let funct3 = rng.below(3);
            let addr = addr & !((1 << funct3) - 1);
            code.extend(li(T0, addr));
            code.extend(halves(s_type(0, T1, T0, funct3)));
        }
        // LR.W, then SC.W at the same address or another.
        _ => {
            code.extend(li(T0, addr & !3));
            code.extend(halves(0x1000_202F | T0 << 15 | rng.pick(&LOADED) << 7));
            if rng.below(2) == 0 {
                let (base, size) = rng.pick(regions);
                code.extend(li(T0, (base + rng.below(size)) & !3));
            }
            code.extend(halves(0x1800_202F | T1 << 20 | T0 << 15 | rng.pick(&LOADED) << 7));
        }
    }
    code
}

/// A program that configures the PMP at random, then makes loads, stores,
/// LR.W and SC.W at random around its regions, in U-mode, in M-mode, or in
/// M-mode with mstatus.MPRV and U-mode in MPP.
///
/// The regions lie in RAM, so that the code in flash and the handler,
/// which skips what faults, always run. Writes to the address registers
/// after the configuration test the locks.
fn random_pmp(seed: u64, accesses: usize) -> Vec<u8> {
    let mut rng = Rng(seed);
    let elf = riscv_asm!(
        "
        la t0, handler
        csrw mtvec, t0
        csrw mcountinhibit, zero
        j words
        .balign 4
    handler:
        csrr t6, mepc
        csrr t5, mcause
        add a7, a7, t5
        addi t6, t6, 4
        csrw mepc, t6
        mret
    words:
        "
    );
    let mut image = flash_image(elf);
    let start = image.iter().rposition(|&byte| byte != 0xFF).unwrap() + 1;
    let start = start.next_multiple_of(4) as u32;

    // NAPOT regions of 32 bytes to all of RAM, as base and size.
    let regions: Vec<(u32, u32)> = (0..8)
        .map(|_| {
            let size = 32 << rng.below(12);
            (RAM_BASE + rng.below(RAM_SIZE / size) * size, size)
        })
        .collect();
    let mut code: Vec<u16> = Vec::new();
    for (i, &(base, size)) in regions.iter().enumerate() {
        code.extend(li(T0, base >> 2 | ((size >> 3) - 1)));
        code.extend(csrw(0x3B0 + i as u32, T0));
    }
    for csr in [0x3A0, 0x3A1] {
        let cfg = (0..4).fold(0, |cfg, byte| {
            // Mostly NAPOT, some off, TOR or NA4, a few locked.
            let a = rng.pick(&[3, 3, 3, 3, 3, 0, 1, 2]) << 3;
            let lock = if rng.below(6) == 0 { 0x80 } else { 0 };
            cfg | (a | lock | rng.below(8)) << (8 * byte)
        });
        code.extend(li(T0, cfg));
        code.extend(csrw(csr, T0));
    }
    code.extend(li(T0, rng.below(256)));
    code.extend(csrw(0xBD0, T0));
    for _ in 0..rng.below(3) {
        code.extend(li(T0, rng.next() << 16 ^ rng.next()));
        code.extend(csrw(0x3B0 + rng.below(8), T0));
    }

    let mode = rng.below(3);
    match mode {
        // U-mode, by MRET to the next instruction.
        0 => {
            let next = start + 2 * (code.len() as u32 + 10);
            code.extend(li(T0, next));
            code.extend(csrw(0x341, T0));
            code.extend(csrw(0x300, 0));
            code.extend(halves(0x3020_0073));
        }
        // M-mode with MPRV and U-mode in MPP.
        1 => {
            code.extend(li(T0, 0x2_0000));
            code.extend(csrw(0x300, T0));
        }
        _ => {}
    }

    for _ in 0..accesses {
        code.extend(random_access(&mut rng, &regions));
    }
    code.extend(halves(0x6F));
    let start = start as usize;
    assert!(start + 2 * code.len() <= FLASH_SIZE as usize, "the program does not fit in flash");
    for (i, half) in code.iter().enumerate() {
        image[start + 2 * i..start + 2 * i + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

#[test]
#[ignore = "needs the Hazard3 tracer"]
fn random_pmp_configurations_run_as_on_hazard3() {
    for seed in 1..=300 {
        compare(&format!("pmp-{seed}"), &random_pmp(seed, 300));
    }
}
