//! Unit tests of the ARMv8-M core: where it differs from the ARMv7-M one,
//! and the instructions and registers that must stop the run while they are
//! not modelled.
//!
//! Sections are those of the ARMv8-M Architecture Reference Manual, DDI
//! 0553B.z, and with 100230 those of the Cortex-M33 Technical Reference
//! Manual, 100230 0004-00.

use microsim_asm::thumb_asm;
use microsim_core::ComponentFault;
use microsim_loader::{EM_ARM, Segment, parse_elf};

use super::{Config, Cpu, cpu, scs};
use crate::Size;
use crate::bare::{FLASH_BASE, Machine, RAM_BASE, RAM_SIZE, Stop};

const STACK_TOP: u32 = RAM_BASE + RAM_SIZE;
const CODE: u32 = FLASH_BASE + 8;
const CPACR: u32 = scs::BASE + scs::reg::CPACR;

type M33 = Machine<Cpu>;

/// The halfwords of a program from `thumb_asm!`. It is linked at the start
/// of flash and runs at [`CODE`], so it must not use its own absolute
/// addresses.
fn code(elf: &[u8]) -> Vec<u16> {
    let segments = parse_elf(elf, EM_ARM).unwrap();
    let [segment] = &segments[..] else { panic!("one segment of code") };
    segment.data.chunks(2).map(|h| u16::from_le_bytes([h[0], h[1]])).collect()
}

/// The end of `code`, where the machine halts.
fn end(code: &[u16]) -> u32 {
    CODE + 2 * code.len() as u32
}

/// A machine configured as `config` with `code` right after the vector
/// table, reset and ready.
fn machine_with(config: Config, code: &[u16]) -> M33 {
    let mut image = Vec::new();
    image.extend(STACK_TOP.to_le_bytes());
    image.extend((CODE | 1).to_le_bytes());
    image.extend(code.iter().flat_map(|h| h.to_le_bytes()));
    // Halt after the code.
    image.extend(0xE7FEu16.to_le_bytes());
    let mut machine = Machine::with_v8m_config(config);
    machine.load(&[Segment { addr: FLASH_BASE, data: image }]).unwrap();
    machine.reset().unwrap();
    machine
}

fn machine(code: &[u16]) -> M33 {
    machine_with(Config::cortex_m33(), code)
}

/// Run `machine` to the end of `code`, or to a fault.
fn finish(mut machine: M33, code: &[u16]) -> Result<M33, ComponentFault> {
    while machine.cpu.pc != end(code) {
        machine.step()?;
    }
    Ok(machine)
}

/// Run `code` after `setup` to its end.
fn run(code: &[u16], setup: impl FnOnce(&mut M33)) -> M33 {
    let mut machine = machine(code);
    setup(&mut machine);
    finish(machine, code).unwrap()
}

/// The fault that `code` stops with after `setup`.
fn fault(code: &[u16], setup: impl FnOnce(&mut M33)) -> ComponentFault {
    let mut machine = machine(code);
    setup(&mut machine);
    match finish(machine, code) {
        Ok(_) => panic!("the code ran without a fault"),
        Err(fault) => fault,
    }
}

/// Why the HardFault was raised that stopped `code`.
fn hard_fault(code: &[u16], setup: impl FnOnce(&mut M33)) -> &'static str {
    match fault(code, setup) {
        ComponentFault::HardFault { why, .. } => why,
        other => panic!("{other:?} is not a HardFault"),
    }
}

/// What the fault of `code`, an instruction that is not modelled, says it
/// is.
fn unsupported(code: &[u16]) -> &'static str {
    match fault(code, permit_fpu) {
        ComponentFault::Unsupported { pc: CODE, what } => what,
        other => panic!("{other:?} is not an unsupported instruction"),
    }
}

/// What the fault of `code`, which is UNPREDICTABLE, says about it.
fn unpredictable(code: &[u16]) -> &'static str {
    match fault(code, permit_fpu) {
        ComponentFault::Unpredictable { pc: CODE, what } => what,
        other => panic!("{other:?} is not UNPREDICTABLE behaviour"),
    }
}

/// Permit the FPU's use, as firmware does with CPACR.
fn permit_fpu(machine: &mut M33) {
    machine.cpu.scs.write(scs::reg::CPACR, 0x00F0_0000, 0).unwrap();
}

/// Load the word at `addr`.
fn read(addr: u32) -> Result<u32, ComponentFault> {
    let code = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    let mut machine = machine(&code);
    machine.cpu.r[1] = addr;
    finish(machine, &code).map(|machine| machine.cpu.r[0])
}

/// Store `value` at `addr`.
fn write(addr: u32, value: u32) -> Result<M33, ComponentFault> {
    let code = code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1]"));
    let mut machine = machine(&code);
    machine.cpu.r[0] = value;
    machine.cpu.r[1] = addr;
    finish(machine, &code)
}

// ---- reset ----

/// TakeReset(): SP_main and the entry point come from the vector table, and
/// "LR = Ones(32)".
#[test]
fn reset_takes_sp_and_pc_from_the_vector_table_and_sets_lr_to_all_ones() {
    let machine = machine(&[]);
    assert_eq!(machine.cpu.msp(), STACK_TOP);
    assert_eq!(machine.cpu.pc, CODE);
    assert_eq!(machine.cpu.lr, 0xFFFF_FFFF);
    assert_eq!(machine.cpu.control(), 0);
}

/// A reset vector without bit 0 clears EPSR.T, and the first instruction
/// raises an INVSTATE UsageFault.
#[test]
fn a_reset_vector_without_the_thumb_bit_faults() {
    let mut machine = Machine::cortex_m33();
    let table = [STACK_TOP.to_le_bytes(), CODE.to_le_bytes()].concat();
    machine.load(&[Segment { addr: FLASH_BASE, data: table }]).unwrap();
    machine.reset().unwrap();
    let why = "execution without the Thumb bit";
    assert_eq!(machine.step(), Err(ComponentFault::HardFault { pc: CODE, why }));
}

// ---- the System Control Space ----

/// 100230 table B2-1: CPUID 0x410F_D214, the Cortex-M33 r0p4.
#[test]
fn cpuid_reads_as_a_cortex_m33_r0p4() {
    assert_eq!(read(0xE000_ED00), Ok(0x410F_D214));
}

/// 100230 table B2-1: MVFR0 0x1011_0021, MVFR1 0x1100_0011 and MVFR2
/// 0x0000_0040. "When the FPU is not implemented, this value is 0x00000000."
#[test]
fn the_floating_point_feature_registers_read_as_the_manual_gives_them() {
    let addrs = [0xE000_EF40, 0xE000_EF44, 0xE000_EF48];
    let values = addrs.map(|addr| read(addr).unwrap());
    assert_eq!(values, [0x1011_0021, 0x1100_0011, 0x0000_0040]);
    let ldr = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    for addr in addrs {
        let mut machine = machine_with(Config { fpu: false, ..Config::cortex_m33() }, &ldr);
        machine.cpu.r[0] = 1;
        machine.cpu.r[1] = addr;
        assert_eq!(finish(machine, &ldr).unwrap().cpu.r[0], 0, "{addr:#x}");
    }
}

/// Section D1.2.14: CP10 and CP11 keep what is written, and the fields of
/// coprocessors that the core does not have are RAZ/WI.
#[test]
fn cpacr_keeps_only_the_access_rights_of_the_fpu() {
    let machine = write(CPACR, 0xFFFF_FFFF).unwrap();
    assert_eq!(machine.cpu.scs.read(scs::reg::CPACR), Ok(0x00F0_0000));
}

/// Section D1.2.14, CP11: "If the value of this field is not programmed to
/// the same value as the CP10 field, then the value is UNKNOWN."
#[test]
fn cpacr_with_different_rights_for_cp10_and_cp11_is_unpredictable() {
    let what = "CPACR with CP10 and CP11 different";
    let fault = write(CPACR, 0x0030_0000).err();
    assert_eq!(fault, Some(ComponentFault::Unpredictable { pc: CODE, what }));
}

/// Section D1.2.14: "Halfword and byte accesses are UNPREDICTABLE."
#[test]
fn a_byte_access_to_cpacr_is_unpredictable() {
    let code = code(thumb_asm!(cpu = "cortex-m33", "ldrb r0, [r1]"));
    assert!(matches!(
        fault(&code, |m| m.cpu.r[1] = CPACR),
        ComponentFault::Unpredictable { pc: CODE, .. }
    ));
}

/// Section D1.2.14: "Privileged access permitted only. Unprivileged
/// accesses generate a fault." LDRT accesses memory as unprivileged code
/// does.
#[test]
fn an_unprivileged_access_to_the_system_control_space_faults() {
    let why = "an unprivileged access to the System Control Space";
    let ldrt = code(thumb_asm!(cpu = "cortex-m33", "ldrt r0, [r1]"));
    assert_eq!(hard_fault(&ldrt, |m| m.cpu.r[1] = CPACR), why);
    let unprivileged =
        code(thumb_asm!(cpu = "cortex-m33", "movs r2, #1\n msr control, r2\n ldr r0, [r1]"));
    assert_eq!(hard_fault(&unprivileged, |m| m.cpu.r[1] = CPACR), why);
}

/// Every register of the System Control Space without a model faults on a
/// read and on a write, naming it (section D1.1).
#[test]
fn registers_without_a_model_fault_by_name() {
    let modelled = [0xD00, 0xD88, 0xF40, 0xF44, 0xF48];
    for offset in (0..0x1000).step_by(4).filter(|offset| !modelled.contains(offset)) {
        let addr = scs::BASE + offset;
        let read = read(addr);
        assert!(matches!(read, Err(ComponentFault::Unmodelled { .. })), "{addr:#x}: {read:?}");
        assert_eq!(write(addr, 0).err(), read.err(), "{addr:#x}");
    }
    let names = [
        (0xE000_E010, "the core's SYST_CSR"),
        (0xE000_E100, "the core's NVIC_ISERn"),
        (0xE000_ED04, "the core's ICSR"),
        (0xE000_ED08, "the core's VTOR"),
        (0xE000_ED0C, "the core's AIRCR"),
        (0xE000_ED14, "the core's CCR"),
        (0xE000_ED94, "the core's MPU_CTRL"),
        (0xE000_EDD0, "the core's SAU_CTRL"),
        (0xE000_EF34, "the core's FPCCR"),
        (0xE000_E000, "a reserved address in the System Control Space"),
    ];
    for (addr, what) in names {
        assert_eq!(read(addr), Err(ComponentFault::Unmodelled { what }));
    }
}

/// The rest of the private peripheral bus has the DWT, the ITM and the
/// Non-secure alias of the System Control Space, none of which has a model.
#[test]
fn the_private_peripheral_bus_faults_outside_the_system_control_space() {
    for addr in [0xE000_1000, 0xE002_ED00, 0xE004_4000] {
        assert!(matches!(read(addr), Err(ComponentFault::Unmodelled { .. })), "{addr:#x}");
    }
}

// ---- what is not modelled ----

/// Instructions that are UNDEFINED or do not exist on ARMv7-M, and SVC,
/// fault by name.
#[test]
fn instructions_that_are_not_modelled_fault_by_name() {
    let acquire = "a load-acquire or store-release";
    let security = "a register of the Non-secure state, of the Security Extension";
    let cases: [(&[u8], &str); 19] = [
        (thumb_asm!(cpu = "cortex-m33", "lda r0, [r1]"), acquire),
        (thumb_asm!(cpu = "cortex-m33", "ldab r0, [r1]"), acquire),
        (thumb_asm!(cpu = "cortex-m33", "ldaexh r0, [r1]"), acquire),
        (thumb_asm!(cpu = "cortex-m33", "stlh r0, [r1]"), acquire),
        (thumb_asm!(cpu = "cortex-m33", "stlex r2, r0, [r1]"), acquire),
        (thumb_asm!(cpu = "cortex-m33", "tt r0, r1"), "TT, TTT, TTA or TTAT"),
        (thumb_asm!(cpu = "cortex-m33", "ttat r0, r1"), "TT, TTT, TTA or TTAT"),
        (thumb_asm!(cpu = "cortex-m33", "sg"), "SG, of the Security Extension"),
        (thumb_asm!(cpu = "cortex-m33", "bxns r0"), "BXNS or BLXNS, of the Security Extension"),
        (thumb_asm!(cpu = "cortex-m33", "blxns r0"), "BXNS or BLXNS, of the Security Extension"),
        (thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlstm r0"), "VLSTM or VLLDM"),
        (thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlldm r0"), "VLSTM or VLLDM"),
        (thumb_asm!(cpu = "cortex-m33", "msr msplim, r0"), "MSPLIM and PSPLIM"),
        (thumb_asm!(cpu = "cortex-m33", "mrs r0, psplim"), "MSPLIM and PSPLIM"),
        (thumb_asm!(cpu = "cortex-m33", "mrs r0, msp_ns"), security),
        (thumb_asm!(cpu = "cortex-m33", "msr control_ns, r0"), security),
        (thumb_asm!(cpu = "cortex-m33", "svc #0"), "SVC, as exceptions are not modelled yet"),
        (thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vadd.f32 s0, s1, s2"), FP),
        (thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmaxnm.f32 s0, s1, s2"), FP),
    ];
    for (elf, what) in cases {
        assert_eq!(unsupported(&code(elf)), what);
    }
}

const FP: &str = "floating-point data processing, which is not modelled yet";

// ---- instructions that differ from ARMv7-M ----

/// Sections C2.2.9.4 and C2.3.4.1: the reserved hints, of 16 and of 32 bits,
/// behave as NOP. ARMv7-M's fault as unallocated.
#[test]
fn reserved_hints_do_nothing() {
    let hints = [0xBF50, 0xBFF0, 0xF3AF, 0x8005, 0xF3AF, 0x80EF];
    let machine = run(&hints, |_| {});
    assert_eq!(machine.cpu.r, [0; 13]);
    assert!(!machine.cpu.sleeping());
}

/// Sections C2.4.27 and C2.4.29: "if m IN {13,15} then UNPREDICTABLE". On
/// ARMv7-M, BX SP and BX PC are not.
#[test]
fn bx_and_blx_through_sp_or_pc_are_unpredictable() {
    let what = "BX or BLX through SP or PC";
    // BX SP, BX PC, BLX SP and BLX PC.
    for op in [0x4768, 0x4778, 0x47E8, 0x47F8] {
        assert_eq!(unpredictable(&[op]), what);
    }
}

/// BXWritePC(): only in Handler mode does an EXC_RETURN value return from
/// an exception. In Thread mode it is an address in the System region, from
/// which nothing can be fetched.
#[test]
fn an_exc_return_value_in_thread_mode_is_an_address() {
    let bx = code(thumb_asm!(cpu = "cortex-m33", "bx lr"));
    let mut machine = machine(&bx);
    machine.cpu.lr = 0xFFFF_FFFD;
    machine.step().unwrap();
    assert_eq!(machine.cpu.pc, 0xFFFF_FFFC);
    let why = "a fetch from an Execute Never region";
    assert_eq!(machine.step(), Err(ComponentFault::HardFault { pc: 0xFFFF_FFFC, why }));
}

/// 100230 section B1.5: the local monitor "treats any store-exclusive access
/// as matching the address of the previous load-exclusive".
#[test]
fn a_store_exclusive_matches_a_load_exclusive_of_any_address() {
    let pair = code(thumb_asm!(
        cpu = "cortex-m33",
        "ldrex r0, [r1]\n strex r2, r3, [r4]\n strex r5, r3, [r4]"
    ));
    let machine = run(&pair, |m| {
        m.cpu.r[1] = RAM_BASE;
        m.cpu.r[3] = 7;
        m.cpu.r[4] = RAM_BASE + 0x100;
    });
    assert_eq!(machine.mem.peek(RAM_BASE + 0x100, Size::Word), Some(7));
    // The first store clears the monitor, and the second fails.
    assert_eq!((machine.cpu.r[2], machine.cpu.r[5]), (0, 1));
}

/// Section E2.1.127, ExecuteFPCheck(): the first floating-point instruction
/// of a context sets CONTROL.FPCA and "FPSCR = FPDSCR[31:0]", which has no
/// flags. ARMv7-M loads only FPDSCR's fields.
#[test]
fn a_new_floating_point_context_loads_all_of_fpscr() {
    let vmov = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0"));
    let machine = run(&vmov, |m| {
        permit_fpu(m);
        m.cpu.r[0] = 5;
        m.cpu.fpscr = 0xF7C0_009F;
    });
    assert_eq!(machine.cpu.s[0], 5);
    assert_eq!(machine.cpu.fpscr, 0);
    assert_eq!(machine.cpu.control(), 4);
}

/// Section D1.2.14, CP10: with 0b00 all accesses to the Floating-point
/// Extension raise a NOCP UsageFault, and with 0b01 unprivileged ones.
#[test]
fn the_fpu_faults_where_cpacr_denies_access() {
    let vmov = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0"));
    let why = "a floating-point instruction while CPACR denies access";
    assert_eq!(hard_fault(&vmov, |_| {}), why);
    let privileged = |m: &mut M33| m.cpu.scs.write(scs::reg::CPACR, 0x0050_0000, 0).unwrap();
    run(&vmov, privileged);
    let unprivileged = code(thumb_asm!(
        cpu = "cortex-m33",
        ".fpu fpv5-sp-d16\n movs r2, #1\n msr control, r2\n vmov s0, r0"
    ));
    assert_eq!(hard_fault(&unprivileged, privileged), why);
}

/// A core without the FPU has no CP10 and CP11, and one without the DSP
/// extension none of its instructions.
#[test]
fn a_core_without_the_extensions_faults_on_their_instructions() {
    let config = Config { fpu: false, dsp: false, ..Config::cortex_m33() };
    let cases: [(&[u8], &str); 2] = [
        (
            thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0"),
            "an instruction for a coprocessor the core does not have",
        ),
        (thumb_asm!(cpu = "cortex-m33", "sadd16 r0, r1, r2"), "an undefined instruction"),
    ];
    for (elf, why) in cases {
        let code = code(elf);
        let fault = finish(machine_with(config, &code), &code).err();
        assert_eq!(fault, Some(ComponentFault::HardFault { pc: CODE, why }));
    }
}

// ---- memory ----

/// 100230 section B1.4.2: unaligned single loads and stores to Normal
/// memory "are converted into two or more aligned AHB transactions".
#[test]
fn an_unaligned_word_in_ram_is_stored_and_loaded() {
    let code = code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1, #1]\n ldr r2, [r1, #1]"));
    let machine = run(&code, |m| {
        m.cpu.r[0] = 0x1122_3344;
        m.cpu.r[1] = RAM_BASE;
    });
    assert_eq!(machine.cpu.r[2], 0x1122_3344);
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(0x2233_4400));
}

/// R_CSKG: "Any unaligned access to Device memory generates an UNALIGNED
/// UsageFault exception." It is UNPREDICTABLE on ARMv7-M.
#[test]
fn an_unaligned_access_to_device_memory_faults() {
    let code = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    let why = "an unaligned access to Device memory";
    assert_eq!(hard_fault(&code, |m| m.cpu.r[1] = 0x4000_0001), why);
}

/// R_DNBD: "An unaligned or multi-word access that crosses a 0.5GB memory
/// region boundary is UNPREDICTABLE."
#[test]
fn an_access_across_a_region_boundary_is_unpredictable() {
    let what = "an access across a region boundary";
    let single = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    let dual = code(thumb_asm!(cpu = "cortex-m33", "ldrd r0, r2, [r1]"));
    for (code, addr) in [(single, 0x1FFF_FFFE), (dual, 0x1FFF_FFFC)] {
        let fault = fault(&code, |m| m.cpu.r[1] = addr);
        assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
    }
}

/// Section B8.1: the Peripheral, Device and System regions are Execute
/// Never.
#[test]
fn a_fetch_from_device_memory_faults() {
    let bx = code(thumb_asm!(cpu = "cortex-m33", "bx r0"));
    for addr in [0x4000_0000, 0xA000_0000, 0xE000_0000] {
        let why = "a fetch from an Execute Never region";
        let fault = fault(&bx, |m| m.cpu.r[0] = addr | 1);
        assert_eq!(fault, ComponentFault::HardFault { pc: addr, why });
    }
}

// ---- special registers ----

/// Section C2.4.126: bits [1:0] of a stack pointer are written as zero, and
/// CONTROL.SPSEL selects the process stack.
#[test]
fn msr_writes_the_stack_pointers_and_control_selects_one() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "msr psp, r0\n movs r1, #2\n msr control, r1\n isb\n mov r2, sp\n mrs r3, msp"
    ));
    let machine = run(&code, |m| m.cpu.r[0] = RAM_BASE + 0x103);
    assert_eq!(machine.cpu.r[2], RAM_BASE + 0x100);
    assert_eq!(machine.cpu.r[3], STACK_TOP);
}

/// RM0456 rev 7 section 22.1: 4 priority bits, the top ones. BASEPRI_MAX
/// writes only a "higher" priority, which is a lower number (section
/// C2.4.126).
#[test]
fn basepri_has_four_bits_and_basepri_max_only_raises_it() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "
        msr basepri, r0
        mrs r1, basepri
        movs r2, #0x90
        msr basepri_max, r2
        mrs r3, basepri
        movs r2, #0x40
        msr basepri_max, r2
        mrs r4, basepri_max
        "
    ));
    let machine = run(&code, |m| m.cpu.r[0] = 0x8F);
    assert_eq!((machine.cpu.r[1], machine.cpu.r[3], machine.cpu.r[4]), (0x80, 0x80, 0x40));
}

/// Sections C2.4.43, C2.4.125 and C2.4.126: unprivileged code cannot change
/// the masks, and reads them as zero.
#[test]
fn unprivileged_code_neither_changes_nor_sees_the_masks() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "
        cpsid i
        movs r0, #1
        msr control, r0
        cpsie i
        mrs r1, primask
        msr faultmask, r0
        mrs r2, control
        "
    ));
    let machine = run(&code, |_| {});
    assert!(machine.cpu.primask);
    assert_eq!((machine.cpu.r[1], machine.cpu.r[2]), (0, 1));
}

// ---- sleep ----

/// Nothing wakes WFI, as no interrupt can be enabled.
#[test]
fn wfi_sleeps() {
    let mut machine = machine(&code(thumb_asm!(cpu = "cortex-m33", "wfi")));
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    machine.cpu.receive_event();
    assert!(!machine.cpu.has_work());
}

/// SEV sets the event register, which the next WFE clears instead of
/// sleeping. The one after sleeps, until an event from outside.
#[test]
fn wfe_sleeps_until_an_event() {
    let code = code(thumb_asm!(cpu = "cortex-m33", "sev\n wfe\n wfe"));
    let mut machine = machine(&code);
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    assert_eq!(machine.cpu.pc, end(&code));
    machine.cpu.receive_event();
    assert_eq!(machine.run(100), Ok(Stop::Halted));
}

// ---- cycles ----

/// The provisional cycles, until they are measured: see [`cpu::cycles`].
#[test]
fn instructions_take_their_provisional_cycles() {
    let cases: [(&[u8], u32); 8] = [
        (thumb_asm!(cpu = "cortex-m33", "adds r0, r0, r1"), 1),
        (thumb_asm!(cpu = "cortex-m33", "b.n .+2"), 2),
        (thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"), 2),
        (thumb_asm!(cpu = "cortex-m33", "str r0, [r1]"), 2),
        (thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1, #2]"), 3),
        (thumb_asm!(cpu = "cortex-m33", "ldrd r0, r2, [r1]"), 3),
        (thumb_asm!(cpu = "cortex-m33", "ldm r1, {r2, r3, r4}"), 4),
        (thumb_asm!(cpu = "cortex-m33", "udiv r0, r2, r1"), cpu::cycles::DIVIDE),
    ];
    for (elf, cycles) in cases {
        let machine = run(&code(elf), |m| m.cpu.r[1] = RAM_BASE);
        assert_eq!(machine.cycles(), u64::from(cycles));
    }
}
