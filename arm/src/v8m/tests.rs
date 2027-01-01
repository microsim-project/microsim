//! Unit tests of the ARMv8-M core: where it differs from the ARMv7-M one,
//! and the instructions and registers that must stop the run while they are
//! not modelled.
//!
//! Sections are those of the ARMv8-M Architecture Reference Manual, DDI
//! 0553B.z, and with 100230 those of the Cortex-M33 Technical Reference
//! Manual, 100230 0004-00.

use microsim_asm::thumb_asm;
use microsim_core::ComponentFault;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::{Config, Cpu, GlobalMonitor, cpu, scs};
use crate::bare::{FLASH_BASE, Machine, RAM_BASE, RAM_SIZE, Stop};
use crate::{Answer, Bus, Size, all};

const STACK_TOP: u32 = RAM_BASE + RAM_SIZE;
const CODE: u32 = FLASH_BASE + 8;
const CPACR: u32 = scs::BASE + scs::reg::CPACR;

type M33 = Machine<Cpu>;

mod calls;
mod coprocessors;
mod crossing;
mod exceptions;
mod fp;
mod fp_data_processing;
mod mpu;
mod rights;
mod security;
mod states;

/// A core that stops on a HardFault, for code without handlers.
fn stopping() -> Config {
    Config { stop_on_hard_fault: true, ..Config::cortex_m33() }
}

/// The halfwords of a program from `thumb_asm!`. It is linked at the start
/// of flash and runs at [`CODE`], so it must not use its own absolute
/// addresses.
fn code(elf: &[u8]) -> Vec<u16> {
    let segments = elf_parse(elf, EM_ARM).unwrap();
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
    machine_with(stopping(), code)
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
    match fault(code, fpu_permit) {
        ComponentFault::Unsupported { pc: CODE, what } => what,
        other => panic!("{other:?} is not an unsupported instruction"),
    }
}

/// What the fault of `code`, which is UNPREDICTABLE, says about it.
fn unpredictable(code: &[u16]) -> &'static str {
    match fault(code, fpu_permit) {
        ComponentFault::Unpredictable { pc: CODE, what } => what,
        other => panic!("{other:?} is not UNPREDICTABLE behaviour"),
    }
}

/// Permit the FPU's use, as firmware does with CPACR.
fn fpu_permit(machine: &mut M33) {
    cpacr_set(machine, 0x00F0_0000);
}

fn cpacr_set(machine: &mut M33, value: u32) {
    machine.cpu.scs.write(scs::reg::CPACR, Size::Word, value, 0, 0).unwrap();
}

/// Set the first word of the RAM.
fn ram_set(machine: &mut M33, value: u32) {
    let Answer::Now(()) = machine.mem.write(RAM_BASE, Size::Word, value, &all, 0).unwrap();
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
        let mut machine = machine_with(Config { fpu: false, ..stopping() }, &ldr);
        machine.cpu.r[0] = 1;
        machine.cpu.r[1] = addr;
        assert_eq!(finish(machine, &ldr).unwrap().cpu.r[0], 0, "{addr:#x}");
    }
}

/// Section D1.2.14: CP10 and CP11 keep what is written, and the fields of
/// coprocessors that the core does not have are RAZ/WI.
#[test]
fn cpacr_keeps_only_the_access_rights_of_the_fpu() {
    let mut machine = write(CPACR, 0xFFFF_FFFF).unwrap();
    assert_eq!(machine.cpu.scs.read(scs::reg::CPACR, Size::Word, 0, 0), Ok(0x00F0_0000));
}

/// Section D1.2.14: CP10 "Defines the access rights for the Floating-point
/// functionality", and of CP11, "The value in this field is ignored."
#[test]
fn cp10_of_cpacr_alone_decides_on_the_fpu() {
    let vmov =
        code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n str r0, [r1]\n vmov s0, r0"));
    let run = |cpacr| {
        let mut machine = machine(&vmov);
        (machine.cpu.r[0], machine.cpu.r[1]) = (cpacr, CPACR);
        finish(machine, &vmov).map(|_| ())
    };
    assert_eq!(run(0x0030_0000), Ok(()));
    assert!(run(0x00C0_0000).is_err());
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
    let modelled = |offset| {
        matches!(
            offset,
            0x004..=0x01C
                | 0x100
                | 0x180
                | 0x200
                | 0x280
                | 0x300
                | 0x380..=0x3BC
                | 0x400..=0x41C
                | 0xD00..=0xD2C
                | 0xD34..=0xD44
                | 0xD88
                | 0xD8C
                | 0xD90..=0xDB8
                | 0xDC0
                | 0xDC4
                | 0xDFC
                | 0xF00
                | 0xF34..=0xF48
        )
    };
    for offset in (0..0x1000).step_by(4).filter(|&offset| !modelled(offset)) {
        let addr = scs::BASE + offset;
        let read = read(addr);
        assert!(matches!(read, Err(ComponentFault::Unmodelled { .. })), "{addr:#x}: {read:?}");
        assert_eq!(write(addr, 0).err(), read.err(), "{addr:#x}");
    }
    let names = [
        (0xE000_E104, "the core's NVIC_ISERn"),
        (0xE000_ED30, "the core's DFSR"),
        (0xE000_EDF0, "the core's DHCSR"),
        (0xE000_EDD0, "the core's SAU_CTRL"),
        (0xE000_E000, "a reserved address in the System Control Space"),
    ];
    for (addr, what) in names {
        assert_eq!(read(addr), Err(ComponentFault::Unmodelled { what }));
    }
}

/// The rest of the private peripheral bus has the ITM and the
/// Non-secure alias of the System Control Space, none of which has a model.
#[test]
fn the_private_peripheral_bus_faults_outside_the_system_control_space() {
    let what = "the private peripheral bus outside the System Control Space";
    // From 0xE004_4000 on it is the chip's, which has nothing there.
    for addr in [0xE000_0000, 0xE002_ED00, 0xE004_3FFC, 0xE004_4000, 0xE00F_FFFC] {
        assert_eq!(read(addr), Err(ComponentFault::Unmodelled { what }), "{addr:#x}");
        assert_eq!(write(addr, 0).err(), read(addr).err(), "{addr:#x}");
    }
}

// ---- what is not modelled ----

/// Instructions that are UNDEFINED or do not exist on ARMv7-M fault by name.
#[test]
fn instructions_that_are_not_modelled_fault_by_name() {
    let security = "a register of the Non-secure state, of the Security Extension";
    let cases: [(&[u8], &str); 2] = [
        (thumb_asm!(cpu = "cortex-m33", "mrs r0, msp_ns"), security),
        (thumb_asm!(cpu = "cortex-m33", "msr control_ns, r0"), security),
    ];
    for (elf, what) in cases {
        assert_eq!(unsupported(&code(elf)), what);
    }
}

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

/// A core in a chip whose global monitor supports exclusive accesses in the
/// first 256 bytes of the RAM, and with EXTEXCLALL set.
fn with_global_monitor(code: &[u16]) -> M33 {
    let monitor = GlobalMonitor { first: RAM_BASE, last: RAM_BASE + 0xFF, granule: 16 };
    let mut machine = machine_with(Config { global_monitor: Some(monitor), ..stopping() }, code);
    machine.cpu.scs.write(scs::reg::ACTLR, Size::Word, EXTEXCLALL, 0, 0).unwrap();
    machine
}

/// 100230 section B2.2: bit 29 of ACTLR.
const EXTEXCLALL: u32 = 1 << 29;

/// 100230 section B2.2: with EXTEXCLALL "All memory requests" of exclusive
/// instructions "respond to HEXOKAY", the answer of the chip's monitor. RP2350
/// datasheet f6dffdf503a8 section 2.1.6: a store succeeds "to the same
/// reservation granule", and elsewhere the monitor "shoots down the exclusive
/// write". Outside the memory with support "exclusive writes aren't
/// suppressed", and report failure.
#[test]
fn extexclall_leaves_exclusive_accesses_to_the_global_monitor() {
    let pair = code(thumb_asm!(cpu = "cortex-m33", "ldrex r0, [r1]\n strex r2, r3, [r4]"));
    for (load, store, status, stored) in [
        (RAM_BASE, RAM_BASE, 0, 7),
        (RAM_BASE, RAM_BASE + 0xC, 0, 7),
        (RAM_BASE, RAM_BASE + 0x10, 1, 0),
        (RAM_BASE + 0x100, RAM_BASE, 1, 0),
        (RAM_BASE + 0x100, RAM_BASE + 0x100, 1, 7),
    ] {
        let mut machine = with_global_monitor(&pair);
        (machine.cpu.r[1], machine.cpu.r[3], machine.cpu.r[4]) = (load, 7, store);
        let machine = finish(machine, &pair).unwrap();
        let found = (machine.cpu.r[2], machine.mem.peek(store, Size::Word));
        assert_eq!(found, (status, Some(stored)), "{load:#x} and {store:#x}");
    }
}

/// RP2350 datasheet f6dffdf503a8 section 2.1.6: a store succeeds if the load
/// "was from the same security and privilege state", and "No other exclusive
/// writes were performed by this PE since".
#[test]
fn a_reservation_is_for_one_store_of_the_same_privilege() {
    let drop = code(thumb_asm!(
        cpu = "cortex-m33",
        "ldrex r0, [r1]\n msr CONTROL, r5\n isb\n strex r2, r3, [r1]\n strex r4, r3, [r1]"
    ));
    for (control, status) in [(0, 0), (1, 1)] {
        let mut machine = with_global_monitor(&drop);
        (machine.cpu.r[1], machine.cpu.r[5]) = (RAM_BASE, control);
        let machine = finish(machine, &drop).unwrap();
        assert_eq!((machine.cpu.r[2], machine.cpu.r[4]), (status, 1), "CONTROL = {control}");
    }
}

/// 100230 section B2.2: ACTLR's other bits disable parts of the core, and
/// EXTEXCLALL needs a monitor in the chip.
#[test]
fn actlr_has_only_extexclall_and_that_with_a_global_monitor() {
    let nop = code(thumb_asm!(cpu = "cortex-m33", "nop"));
    let mut machine = with_global_monitor(&nop);
    assert_eq!(machine.cpu.scs.read(scs::reg::ACTLR, Size::Word, 0, 0), Ok(EXTEXCLALL));
    let fault = Err(ComponentFault::Unmodelled { what: "the core's ACTLR" });
    let set = |m: &mut M33, value| m.cpu.scs.write(scs::reg::ACTLR, Size::Word, value, 0, 0);
    assert_eq!(set(&mut machine, EXTEXCLALL | 1 << 2).map(|_| ()), fault);
    assert_eq!(set(&mut self::machine(&nop), EXTEXCLALL).map(|_| ()), fault);
}

/// 100230 section C.9: "Exclusive accesses to the PPB memory region
/// (0xE0000000:0xE00FFFFF) do not update the internal local exclusive
/// monitor", and "the status register is always updated with the value 0".
#[test]
fn exclusives_on_the_private_peripheral_bus_pass_the_monitor_by() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "
        @ The monitor is open, and the store happens.
        strex r2, r3, [r4]
        @ This load does not close it, so a store to RAM fails.
        ldrex r5, [r4]
        strex r6, r3, [r1]
        @ These leave it closed, so a store to RAM happens.
        ldrex r7, [r1]
        ldaex r7, [r4]
        stlex r8, r3, [r4]
        strex r9, r3, [r1]
        "
    ));
    let machine = run(&code, |m| {
        m.cpu.r[1] = RAM_BASE;
        m.cpu.r[2] = 9;
        m.cpu.r[3] = 0x00F0_0000;
        m.cpu.r[4] = CPACR;
    });
    assert_eq!((machine.cpu.r[2], machine.cpu.r[5]), (0, 0x00F0_0000));
    assert_eq!((machine.cpu.r[6], machine.cpu.r[7]), (1, 0x00F0_0000));
    assert_eq!((machine.cpu.r[8], machine.cpu.r[9]), (0, 0));
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(0x00F0_0000));
}

// ---- load-acquire and store-release ----

/// Sections C2.4.68, C2.4.69 and C2.4.73: LDA loads a word, and LDAB and LDAH
/// a byte and a halfword, zero-extended.
#[test]
fn a_load_acquire_loads_a_word_or_zero_extends_what_is_smaller() {
    let cases: [(&[u8], u32); 3] = [
        (thumb_asm!(cpu = "cortex-m33", "lda r0, [r1]"), 0xF1F2_F3F4),
        (thumb_asm!(cpu = "cortex-m33", "ldah r0, [r1]"), 0xF3F4),
        (thumb_asm!(cpu = "cortex-m33", "ldab r0, [r1]"), 0xF4),
    ];
    for (elf, value) in cases {
        let machine = run(&code(elf), |m| {
            ram_set(m, 0xF1F2_F3F4);
            m.cpu.r[1] = RAM_BASE;
        });
        assert_eq!(machine.cpu.r[0], value);
        assert_eq!(machine.cpu.r[1], RAM_BASE);
    }
}

/// Sections C2.4.216, C2.4.217 and C2.4.221: STL stores a word, STLB
/// `R[t][7:0]` and STLH `R[t][15:0]`.
#[test]
fn a_store_release_stores_as_much_of_the_register_as_its_size() {
    let cases: [(&[u8], u32); 3] = [
        (thumb_asm!(cpu = "cortex-m33", "stl r0, [r1]"), 0xF1F2_F3F4),
        (thumb_asm!(cpu = "cortex-m33", "stlh r0, [r1]"), 0x1111_F3F4),
        (thumb_asm!(cpu = "cortex-m33", "stlb r0, [r1]"), 0x1111_11F4),
    ];
    for (elf, value) in cases {
        let machine = run(&code(elf), |m| {
            ram_set(m, 0x1111_1111);
            m.cpu.r[0] = 0xF1F2_F3F4;
            m.cpu.r[1] = RAM_BASE;
        });
        assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(value));
    }
}

/// Sections C2.4.70 to C2.4.72 and C2.4.218 to C2.4.220: the exclusive forms
/// use the same monitor as LDREX and STREX. The store's status is 0 "If the
/// operation updates memory", and 1 if it "fails to update memory".
#[test]
fn a_store_release_exclusive_stores_only_after_an_exclusive_load() {
    let cases: [(&[u8], u32, u32); 5] = [
        (
            thumb_asm!(
                cpu = "cortex-m33",
                "ldaex r0, [r1]\n stlex r2, r3, [r1]\n stlex r4, r5, [r1]"
            ),
            0x1122_3344,
            0xF1F2_F3F4,
        ),
        (
            thumb_asm!(
                cpu = "cortex-m33",
                "ldaexh r0, [r1]\n stlexh r2, r3, [r1]\n stlexh r4, r5, [r1]"
            ),
            0x3344,
            0x1122_F3F4,
        ),
        (
            thumb_asm!(
                cpu = "cortex-m33",
                "ldaexb r0, [r1]\n stlexb r2, r3, [r1]\n stlexb r4, r5, [r1]"
            ),
            0x44,
            0x1122_33F4,
        ),
        (
            thumb_asm!(
                cpu = "cortex-m33",
                "ldrex r0, [r1]\n stlex r2, r3, [r1]\n strex r4, r5, [r1]"
            ),
            0x1122_3344,
            0xF1F2_F3F4,
        ),
        (
            thumb_asm!(
                cpu = "cortex-m33",
                "ldaex r0, [r1]\n strex r2, r3, [r1]\n stlex r4, r5, [r1]"
            ),
            0x1122_3344,
            0xF1F2_F3F4,
        ),
    ];
    for (elf, loaded, stored) in cases {
        let machine = run(&code(elf), |m| {
            ram_set(m, 0x1122_3344);
            m.cpu.r[1] = RAM_BASE;
            m.cpu.r[2] = 9;
            m.cpu.r[3] = 0xF1F2_F3F4;
        });
        assert_eq!((machine.cpu.r[0], machine.cpu.r[2], machine.cpu.r[4]), (loaded, 0, 1));
        assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(stored));
    }
}

/// Sections E2.1.297, MemO[], and E2.1.125, ExclusiveMonitorsPass(): an
/// unaligned address raises an UNALIGNED UsageFault, in Normal memory too,
/// and whether the monitor lets the store pass or not.
#[test]
fn an_unaligned_load_acquire_or_store_release_faults() {
    let plain = "an unaligned load-acquire or store-release";
    let exclusive = "an unaligned exclusive load or store";
    let cases: [(&[u8], &str); 8] = [
        (thumb_asm!(cpu = "cortex-m33", "lda r0, [r1]"), plain),
        (thumb_asm!(cpu = "cortex-m33", "ldah r0, [r1]"), plain),
        (thumb_asm!(cpu = "cortex-m33", "stl r0, [r1]"), plain),
        (thumb_asm!(cpu = "cortex-m33", "stlh r0, [r1]"), plain),
        (thumb_asm!(cpu = "cortex-m33", "ldaex r0, [r1]"), exclusive),
        (thumb_asm!(cpu = "cortex-m33", "ldaexh r0, [r1]"), exclusive),
        (thumb_asm!(cpu = "cortex-m33", "stlex r2, r0, [r1]"), exclusive),
        (thumb_asm!(cpu = "cortex-m33", "stlexh r2, r0, [r1]"), exclusive),
    ];
    for (elf, why) in cases {
        assert_eq!(hard_fault(&code(elf), |m| m.cpu.r[1] = RAM_BASE + 1), why);
    }
}

/// Sections C2.4.68 to C2.4.73 and C2.4.216 to C2.4.221: "if t IN {13,15} ||
/// n == 15 then UNPREDICTABLE", and for the status of a store "if d == n ||
/// d == t" as well. The base may be SP.
#[test]
fn a_load_acquire_or_store_release_with_registers_it_cannot_use_is_unpredictable() {
    let plain = "a load-acquire or store-release with SP or PC";
    let exclusive = "an exclusive load or store with SP or PC";
    let status = "an exclusive store with its status in SP, PC, Rn or Rt";
    let ones = "a load-acquire or store-release with a (1) bit clear";
    let cases = [
        // LDA SP, [R1], LDA PC, [R1], LDA R0, [PC] and STL SP, [R1].
        ([0xE8D1, 0xDFAF], plain),
        ([0xE8D1, 0xFFAF], plain),
        ([0xE8DF, 0x0FAF], plain),
        ([0xE8C1, 0xDFAF], plain),
        // LDAEX SP, [R1], LDAEXB R0, [PC] and STLEX R2, PC, [R1].
        ([0xE8D1, 0xDFEF], exclusive),
        ([0xE8DF, 0x0FCF], exclusive),
        ([0xE8C1, 0xFFE2], exclusive),
        // STLEX with its status in SP, PC, Rn and Rt.
        ([0xE8C1, 0x0FED], status),
        ([0xE8C1, 0x0FEF], status),
        ([0xE8C1, 0x0FE1], status),
        ([0xE8C1, 0x0FE0], status),
        // LDA, LDAEX, STL and STLEX.
        ([0xE8D1, 0x0EAF], ones),
        ([0xE8D1, 0x0FEE], ones),
        ([0xE8C1, 0x0FAE], ones),
        ([0xE8C1, 0x0EE2], ones),
    ];
    for (op, what) in cases {
        assert_eq!(unpredictable(&op), what, "{op:x?}");
    }
    let lda = code(thumb_asm!(cpu = "cortex-m33", "mov sp, r1\n lda r0, [sp]"));
    let machine = run(&lda, |m| {
        m.cpu.r[1] = RAM_BASE;
        ram_set(m, 5);
    });
    assert_eq!(machine.cpu.r[0], 5);
}

// ---- TT, and the instructions of the Security Extension ----

/// Sections D1.2.269, TT_RESP, E2.1.102, DefaultPermissions(), and E2.1.306,
/// MPUCheck(): with the MPU off, any address is "Readable", bit 18, and "Read
/// and writable", bit 19, with privilege or without, and in no region.
#[test]
fn tt_and_ttt_permit_everything_without_an_mpu() {
    let code = code(thumb_asm!(cpu = "cortex-m33", "tt r0, r1\n ttt r2, r1"));
    for addr in [0, FLASH_BASE, RAM_BASE + 1, 0x4000_0000, 0xE000_ED00, 0xFFFF_FFFF] {
        let machine = run(&code, |m| m.cpu.r[1] = addr);
        assert_eq!((machine.cpu.r[0], machine.cpu.r[2]), (0x000C_0000, 0x000C_0000));
    }
}

/// Section E2.1.408, TTResp(): "MPU region information only available when
/// privileged or when inspecting the other MPU state".
#[test]
fn tt_and_ttt_tell_unprivileged_code_nothing() {
    let code =
        code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n isb\n tt r0, r1\n ttt r2, r1"));
    let machine = run(&code, |m| (m.cpu.r[0], m.cpu.r[2], m.cpu.r[3]) = (9, 9, 1));
    assert_eq!((machine.cpu.r[0], machine.cpu.r[2]), (0, 0));
}

/// Section C2.4.254: "if d IN {13,15} || n == 15 then UNPREDICTABLE", and bits
/// 5 to 0 are (0).
#[test]
fn tt_with_registers_it_cannot_use_is_unpredictable() {
    let registers = "TT or TTT into SP or PC, or of PC";
    // TT SP, R1, TT PC, R1 and TT R0, PC.
    for op in [[0xE841, 0xFD00], [0xE841, 0xFF00], [0xE84F, 0xF000]] {
        assert_eq!(unpredictable(&op), registers);
    }
    assert_eq!(unpredictable(&[0xE841, 0xF001]), "TT or TTT with a (0) bit set");
}

/// Section C2.4.180: "If the address of this instruction is in Non-secure
/// memory the instruction behaves as a NOP", and its operation does nothing
/// without the Security Extension.
#[test]
fn sg_does_nothing() {
    let code = code(thumb_asm!(cpu = "cortex-m33", "sg"));
    let machine = run(&code, |m| m.cpu.lr = 0x0800_0001);
    assert_eq!(machine.cpu.lr, 0x0800_0001);
    assert_eq!((machine.cpu.r, machine.cpu.xpsr()), ([0; 13], 1 << 24));
}

/// BXNS and BLXNS are "UNDEFINED if executed in Non-secure state, or if the
/// Security Extension is not implemented" (sections C2.4.27 and C2.4.29), and
/// TTA and TTAT, and VLSTM and VLLDM, outside Secure state (sections
/// C2.4.254, C2.4.367 and C2.4.368).
#[test]
fn the_instructions_of_the_secure_state_are_undefined() {
    let cases: [&[u8]; 6] = [
        thumb_asm!(cpu = "cortex-m33", "bxns r0"),
        thumb_asm!(cpu = "cortex-m33", "blxns r0"),
        thumb_asm!(cpu = "cortex-m33", "tta r0, r1"),
        thumb_asm!(cpu = "cortex-m33", "ttat r0, r1"),
        thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlstm r0"),
        thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlldm r0"),
    ];
    for elf in cases {
        assert_eq!(hard_fault(&code(elf), fpu_permit), "an undefined instruction");
    }
}

/// I_GGMG: "Arm recommends that a NOCP UsageFault takes precedence over
/// UNDEFINSTR faults for all instructions" of a coprocessor, except VLLDM and
/// VLSTM. The model follows that, with CPACR denying access and without the
/// FPU.
#[test]
fn vlstm_and_vlldm_are_undefined_before_they_are_denied() {
    let cases: [&[u8]; 2] = [
        thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlstm r0"),
        thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlldm r0"),
    ];
    let why = "an undefined instruction";
    for code in cases.map(code) {
        assert_eq!(hard_fault(&code, |_| {}), why);
        let machine = machine_with(Config { fpu: false, ..stopping() }, &code);
        let fault = finish(machine, &code).err();
        assert_eq!(fault, Some(ComponentFault::HardFault { pc: CODE, why }));
    }
}

// ---- the floating-point extension ----

/// Section E2.1.127, ExecuteFPCheck(): the first floating-point instruction
/// of a context sets CONTROL.FPCA and "FPSCR = FPDSCR[31:0]", which has no
/// flags. ARMv7-M loads only FPDSCR's fields.
#[test]
fn a_new_floating_point_context_loads_all_of_fpscr() {
    let vmov = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0"));
    let machine = run(&vmov, |m| {
        fpu_permit(m);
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
    let privileged = |m: &mut M33| cpacr_set(m, 0x0050_0000);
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
    let config = Config { fpu: false, dsp: false, ..stopping() };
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
    machine.cpu.event_receive();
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
    machine.cpu.event_receive();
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
