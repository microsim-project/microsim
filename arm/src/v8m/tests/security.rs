//! Unit tests of the Security Extension: what each Security state sees, and
//! what a core that stays in Non-secure state lacks.
//!
//! Section numbers are those of DDI 0553B.z.

use super::exceptions::*;
use super::*;
use crate::nvic::exception::*;
use crate::v8m::cpu::cpuid;
use crate::v8m::{Attribute, Idau, Security};

const NVIC_ITNS0: u32 = 0xE000_E380;
const AIRCR: u32 = 0xE000_ED0C;
const SCR: u32 = 0xE000_ED10;
const SHPR1: u32 = 0xE000_ED18;
const ID_PFR0: u32 = 0xE000_ED40;
const ID_PFR1: u32 = 0xE000_ED44;
const NSACR: u32 = 0xE000_ED8C;
const SAU_CTRL: u32 = 0xE000_EDD0;
const SAU_TYPE: u32 = 0xE000_EDD4;
const SAU_RNR: u32 = 0xE000_EDD8;
const SAU_RBAR: u32 = 0xE000_EDDC;
const SAU_RLAR: u32 = 0xE000_EDE0;
const SFSR: u32 = 0xE000_EDE4;
const SFAR: u32 = 0xE000_EDE8;
const CCR: u32 = 0xE000_ED14;
const STKOF: u32 = 1 << 20;
const FPCCR: u32 = 0xE000_EF34;
const VTOR_NS: u32 = 0xE002_ED08;
const CPACR_NS: u32 = 0xE002_ED88;

/// The registers of the Secure state alone.
const SECURE_ONLY: [u32; 8] = [NSACR, SAU_CTRL, SAU_TYPE, SAU_RNR, SAU_RBAR, SAU_RLAR, SFSR, SFAR];

/// EXC_RETURN from a Secure handler to Secure Thread mode on the main stack,
/// with a standard frame and with an extended one (section D1.2.96).
const SECURE_TO_THREAD: u32 = 0xFFFF_FFF9;
const SECURE_TO_THREAD_WITH_FP: u32 = 0xFFFF_FFE9;
const TO_THREAD_WITH_FP: u32 = 0xFFFF_FFA8;

/// A core with both states, with an IDAU that numbers its regions by the upper
/// four bits of the address, as the LPC55S69's does, and leaves it to the SAU
/// what is Secure.
pub(super) const SECURE: Security = Security::Secure {
    sau_regions: 8,
    idau: |addr, _| Idau { attribute: Attribute::NonSecure, region: Some((addr >> 28) as u8) },
};
/// What an IDAU without regions says.
const NO_REGION: Idau = Idau { attribute: Attribute::NonSecure, region: None };

const STATES: [Security; 3] = [Security::Absent, Security::NonSecure, SECURE];

pub(super) fn config(security: Security) -> Config {
    Config { security, ..Config::cortex_m33() }
}

/// A machine in `security` that runs `main`, as [`machine_with_handlers`].
pub(super) fn machine_in(security: Security, main: &[u16], own: &[(u32, &[u16])]) -> M33 {
    machine_with_handlers_and(config(security), main, own)
}

/// Run `code` in `security` after `setup`, to its end or a fault.
fn run_in(
    security: Security,
    code: &[u16],
    setup: impl FnOnce(&mut M33),
) -> Result<M33, ComponentFault> {
    let config = Config { stop_on_hard_fault: true, ..config(security) };
    let mut machine = machine_with(config, code);
    setup(&mut machine);
    finish(machine, code)
}

/// Load the word at `addr`, or store `value` there, with an instruction.
fn read_in(security: Security, addr: u32) -> Result<u32, ComponentFault> {
    let ldr = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    run_in(security, &ldr, |m| m.cpu.r[1] = addr).map(|m| m.cpu.r[0])
}

fn write_in(security: Security, addr: u32, value: u32) -> Result<M33, ComponentFault> {
    let str = code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1]"));
    run_in(security, &str, |m| (m.cpu.r[0], m.cpu.r[1]) = (value, addr))
}

/// Write `value` to the register at `addr` in Secure state, and read it back.
fn kept(addr: u32, value: u32) -> u32 {
    let mut m = write_in(SECURE, addr, value).unwrap();
    peek(&mut m, addr)
}

/// Read a register of the Non-secure state through its alias, without running
/// an instruction. `addr` is that of the register itself.
pub(super) fn peek_ns(m: &mut M33, addr: u32) -> u32 {
    let cycle = m.cycles();
    m.cpu.scs.non_secure_read(addr - scs::BASE, Size::Word, cycle, m.cpu.ipsr).unwrap()
}

/// As [`peek_ns`], to write the register.
pub(super) fn poke_ns(m: &mut M33, addr: u32, value: u32) -> scs::Requests {
    let cycle = m.cycles();
    m.cpu.scs.non_secure_write(addr - scs::BASE, Size::Word, value, cycle, 0).unwrap()
}

fn unmodelled(what: &'static str) -> Option<ComponentFault> {
    Some(ComponentFault::Unmodelled { what })
}

fn is_unpredictable<T>(result: &Result<T, ComponentFault>) -> bool {
    matches!(result, Err(ComponentFault::Unpredictable { .. }))
}

// ---- the same program in each state ----

/// Software need not know which state it is in: a program with an SVC, an
/// interrupt and floating-point arithmetic gives the same result in each.
#[test]
fn a_program_runs_alike_in_each_state_and_without_the_extension() {
    let main = code(thumb_asm!(
        cpu = "cortex-m33",
        "
        .fpu fpv5-sp-d16
        str r5, [r4]
        dsb
        isb
        vmov.f32 s0, #1.5
        svc #0
        str r7, [r6]
        vadd.f32 s0, s0, s0
        vmov r9, s0
        mrs r10, control
        and r10, #7
        "
    ));
    let svc = code(thumb_asm!(
        cpu = "cortex-m33",
        ".fpu fpv5-sp-d16\n vmov.f32 s0, #2.0\n add r8, #1\n bx lr"
    ));
    let irq = code(thumb_asm!(cpu = "cortex-m33", "add r8, #16\n bx lr"));
    for security in STATES {
        let mut m = machine_in(security, &main, &[(SVCALL, &svc), (IRQ0, &irq)]);
        poke(&mut m, 0xE000_E100, 1).unwrap();
        (m.cpu.r[4], m.cpu.r[5]) = (CPACR, 0x00F0_0000);
        (m.cpu.r[6], m.cpu.r[7]) = (0xE000_E200, 1);
        run_to(&mut m, MAIN + 2 * main.len() as u32);
        let results = (m.cpu.r[8], m.cpu.r[9], m.cpu.r[10], m.cpu.sp());
        assert_eq!(results, (17, 0x4040_0000, 4, STACK_TOP), "{security:?}");
    }
}

// ---- exceptions ----

/// Section D1.2.96: an exception from Secure to Secure state has S, DCRS and
/// ES set in EXC_RETURN. In Non-secure state S and ES are clear, as without
/// the extension.
#[test]
fn exc_return_tells_the_security_state() {
    let states = [
        (Security::Absent, TO_THREAD),
        (Security::NonSecure, TO_THREAD),
        (SECURE, SECURE_TO_THREAD),
    ];
    for (security, exc_return) in states {
        let mut m = machine_in(security, &svc(), &[(SVCALL, &bx_lr())]);
        m.step().unwrap();
        assert_eq!((m.cpu.ipsr, m.cpu.lr), (SVCALL, exc_return));
        m.step().unwrap();
        assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.sp()), (0, MAIN + 2, STACK_TOP));
    }
}

/// Section B3.20, R_MRDS: exception entry clears r0 to r3, r12 and APSR "if
/// the exception being take does not target the Secure state". Otherwise they
/// are UNKNOWN, and stay as they were here.
#[test]
fn entry_to_the_non_secure_state_clears_the_stacked_registers() {
    let old = std::array::from_fn(|n| 0x100 + n as u32);
    let mut cleared = old;
    cleared[..4].fill(0);
    cleared[12] = 0;
    let states = [
        (Security::Absent, old, 0xF000_0000),
        (Security::NonSecure, cleared, 0),
        (SECURE, old, 0xF000_0000),
    ];
    for (security, r, apsr) in states {
        let mut m = machine_in(security, &svc(), &[(SVCALL, &bx_lr())]);
        (m.cpu.r, m.cpu.apsr) = (old, 0xF000_0000);
        m.step().unwrap();
        assert_eq!((m.cpu.r, m.cpu.apsr), (r, apsr), "{security:?}");
        m.step().unwrap();
        assert_eq!((m.cpu.r, m.cpu.apsr), (old, 0xF000_0000));
    }
}

/// Section E2.1.420, ValidateExceptionReturn(): an EXC_RETURN of the other
/// state fails its checks, or returns there, which a core that stays in
/// Non-secure state has no model of. One with bit 1 set is UNPREDICTABLE.
#[test]
fn an_exc_return_of_a_state_that_the_core_lacks_stops_the_run() {
    let what = "an exception return with an EXC_RETURN of the other Security state";
    let values = [0xFFFF_FFF9, 0xFFFF_FFB9, 0xFFFF_FFF8, 0xFFFF_FF98];
    for value in values {
        let mut m = machine_in(Security::NonSecure, &svc(), &[(SVCALL, &bx_lr())]);
        m.step().unwrap();
        m.cpu.lr = value;
        let expected = ComponentFault::Unsupported { pc: OWN_HANDLERS, what };
        assert_eq!(run_to_fault(&mut m), expected, "{value:#x}");
    }
    for security in STATES {
        let mut m = machine_in(security, &svc(), &[(SVCALL, &bx_lr())]);
        m.step().unwrap();
        m.cpu.lr |= 2;
        assert!(is_unpredictable(&m.step()));
    }
}

/// Section E2.1.263, IsReturn(): with the extension a branch to 0xFEFF_FFFE or
/// 0xFEFF_FFFF, FNC_RETURN, returns to Secure state, in any mode, which a core
/// that stays in Non-secure state has no model of. Without, it is an address.
#[test]
fn a_function_return_without_a_secure_state_stops_the_run() {
    let what = "a function return to the Secure state, on a core without one";
    for target in [0xFEFF_FFFE, 0xFEFF_FFFF] {
        let fault = run_in(Security::NonSecure, &bx_lr(), |m| m.cpu.lr = target).err();
        assert_eq!(fault, Some(ComponentFault::Unsupported { pc: CODE, what }));
        let fault = run_in(Security::Absent, &bx_lr(), |m| m.cpu.lr = target).err();
        assert!(matches!(fault, Some(ComponentFault::HardFault { pc: 0xFEFF_FFFE, .. })));
    }
}

// ---- the System Control Space ----

/// 100230 0003-00 and 0004-00 table B2-1: CPUID is 0x410F_D213 for r0p3 and
/// 0x410F_D214 for r0p4. The RP2350's datasheet, table 206, has 0x411F_D210,
/// which is r1p0.
#[test]
fn cpuid_tells_the_revision() {
    for (cpuid, value) in [
        (cpuid::CORTEX_M33_R0P3, 0x410F_D213),
        (cpuid::CORTEX_M33_R0P4, 0x410F_D214),
        (cpuid::CORTEX_M33_R1P0, 0x411F_D210),
    ] {
        let ldr = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
        let mut m = machine_with(Config { cpuid, ..stopping() }, &ldr);
        m.cpu.r[1] = 0xE000_ED00;
        assert_eq!(finish(m, &ldr).unwrap().cpu.r[0], value);
    }
}

/// 100230 0003-00 table B2-1, note c: "ID_PFR1\[7:4\] reads as 0b0001 if the
/// Security Extension is supported otherwise ID_PFR1\[7:4\] reads as 0b0000",
/// from either state.
#[test]
fn id_pfr1_tells_whether_the_core_has_the_extension() {
    for (security, id_pfr1) in STATES.into_iter().zip([0x200, 0x210, 0x210]) {
        assert_eq!(read_in(security, ID_PFR0), Ok(0x30));
        assert_eq!(read_in(security, ID_PFR1), Ok(id_pfr1));
    }
}

/// Section D1.2: NSACR, the SAU's registers, SFSR and SFAR are "RAZ/WI when
/// accessed as Non-secure". Without the extension they fault here, but for
/// NSACR.
#[test]
fn the_registers_of_the_secure_state_read_as_zero_from_the_non_secure_one() {
    for addr in SECURE_ONLY {
        let mut m = write_in(Security::NonSecure, addr, u32::MAX).unwrap();
        assert_eq!(peek(&mut m, addr), 0, "{addr:#x}");
        if addr != NSACR {
            let fault = read_in(Security::Absent, addr);
            assert!(matches!(fault, Err(ComponentFault::Unmodelled { .. })));
        }
    }
}

/// Section D1.2.181: "If the Security Extension is not implemented this
/// register returns a value of 0x00000CFF". The start-up code of NXP's LPC55S69
/// writes to that of such a core.
#[test]
fn nsacr_has_a_fixed_value_without_the_extension() {
    for value in [0, 0xCFF] {
        let mut m = write_in(Security::Absent, NSACR, value).unwrap();
        assert_eq!(peek(&mut m, NSACR), 0xCFF);
    }
}

/// Section D1.2, for each of them: "This register is word accessible only.
/// Halfword and byte accesses are UNPREDICTABLE."
#[test]
fn a_byte_access_to_a_register_of_the_secure_state_is_unpredictable() {
    let ldrb = code(thumb_asm!(cpu = "cortex-m33", "ldrb r0, [r1]"));
    for addr in SECURE_ONLY {
        for security in [Security::NonSecure, SECURE] {
            assert!(is_unpredictable(&run_in(security, &ldrb, |m| m.cpu.r[1] = addr)));
        }
        let absent = run_in(Security::Absent, &ldrb, |m| m.cpu.r[1] = addr);
        assert_eq!(is_unpredictable(&absent), addr == NSACR);
    }
}

/// Section D1.2.3: BFHFNMINS reads as zero after reset into Secure state,
/// where PRIS and SYSRESETREQS keep what is written. In Non-secure state
/// BFHFNMINS reads as Secure software left it, set, and the others are RAZ/WI.
/// "The effect of setting both BFHFNMINS and PRIS to 1 is UNPREDICTABLE."
#[test]
fn aircr_has_the_bits_of_each_state() {
    for (security, reset, written) in [
        (Security::Absent, 0xFA05_2000, 0xFA05_2300),
        (Security::NonSecure, 0xFA05_2000, 0xFA05_2300),
        (SECURE, 0xFA05_0000, 0xFA05_4308),
    ] {
        let mut m = machine_in(security, &[], &[]);
        assert_eq!(peek(&mut m, AIRCR), reset);
        assert!(!poke(&mut m, AIRCR, 0x05FA_4308).unwrap().reset);
        assert_eq!(peek(&mut m, AIRCR), written);
        assert!(poke(&mut m, AIRCR, 0x05FA_0004).unwrap().reset);
    }
    assert_eq!(kept(AIRCR, 0x05FA_2000), 0xFA05_2000);
    assert!(is_unpredictable(&write_in(SECURE, AIRCR, 0x05FA_6000)));
}

/// Section D1.2.230: SLEEPDEEPS, bit 3, is RAZ/WI from Non-secure state.
#[test]
fn scr_has_sleepdeeps_in_secure_state() {
    for (security, scr) in STATES.into_iter().zip([0x10, 0x10, 0x18]) {
        let mut m = write_in(security, SCR, 0x18).unwrap();
        assert_eq!(peek(&mut m, SCR), scr);
    }
}

/// Sections D1.2.233 and D1.2.234: SECUREFAULTENA, and PRI_7 of SHPR1 with the
/// four bits implemented, are RAZ/WI from Non-secure state.
#[test]
fn secure_fault_is_enabled_and_has_a_priority_in_secure_state() {
    for (security, enabled, priority) in
        [(Security::Absent, 0, 0), (Security::NonSecure, 0, 0), (SECURE, 1 << 19, 0xA0 << 24)]
    {
        let mut m = write_in(security, SHCSR, 1 << 19).unwrap();
        assert_eq!(peek(&mut m, SHCSR), enabled);
        let mut m = write_in(security, SHPR1, 0xABCD_0000).unwrap();
        assert_eq!(peek(&mut m, SHPR1), priority | 0x00C0_0000);
    }
    for (bit, kept) in [(4, 1 << 4), (20, 0)] {
        let m = write_in(SECURE, SHCSR, 1 << bit | 1 << 19);
        assert_eq!(peek(&mut m.unwrap(), SHCSR) & 1 << 4, kept);
        write_in(Security::NonSecure, SHCSR, 1 << bit).unwrap();
    }
}

/// Section D1.2.188: the bits of NVIC_ITNSn give interrupts to the Non-secure
/// state. Those of interrupts that the chip does not have are RES0.
#[test]
fn itns_has_a_bit_for_each_interrupt_of_the_chip() {
    let mut m = machine_with(Config { irq_count: 40, ..config(SECURE) }, &[]);
    for (n, bits) in [(0, u32::MAX), (1, 0xFF), (2, 0), (15, 0)] {
        let addr = NVIC_ITNS0 + 4 * n;
        assert_eq!(peek(&mut m, addr), 0);
        poke(&mut m, addr, u32::MAX).unwrap();
        assert_eq!(peek(&mut m, addr), bits);
    }
    poke(&mut m, NVIC_ITNS0, 1 << 31).unwrap();
    assert_eq!((peek(&mut m, NVIC_ITNS0), peek(&mut m, NVIC_ITNS0 + 4)), (1 << 31, 0xFF));
}

/// Section D1.2.181: CP10 and CP11 of NSACR are to be the same, and are RAZ/WI
/// without the FPU. So is the bit of a coprocessor that the core does not have.
#[test]
fn nsacr_keeps_the_bits_of_the_fpu() {
    assert_eq!(kept(NSACR, 0xCFF), 0xC00);
    for value in [0x400, 0x800] {
        assert!(is_unpredictable(&write_in(SECURE, NSACR, value)));
    }
    let mut m = machine_with(Config { fpu: false, ..config(SECURE) }, &[]);
    poke(&mut m, NSACR, 0xC00).unwrap();
    assert_eq!(peek(&mut m, NSACR), 0);
}

/// Section D1.2.100: S is set after reset into Secure state, so that FPCCR is
/// 0xC000_0004 (100230 0004-00 table B5-1), and LSPENS and CLRONRETS are bits
/// of the Secure state alone, and so is TS.
#[test]
fn fpccr_has_the_bits_of_each_state() {
    let value = 0xF800_0004;
    for (security, reset, written) in [
        (Security::Absent, 0xC000_0000, 0xD000_0000),
        (Security::NonSecure, 0xC000_0000, 0xD000_0000),
        (SECURE, 0xC000_0004, value),
    ] {
        assert_eq!(read_in(security, FPCCR), Ok(reset));
        let mut m = write_in(security, FPCCR, value).unwrap();
        assert_eq!(peek(&mut m, FPCCR), written);
    }
    let mut m = write_in(SECURE, FPCCR, 0xC400_0004).unwrap();
    assert_eq!((peek(&mut m, FPCCR), peek_ns(&mut m, FPCCR)), (0xC400_0004, 0xC000_0000));
    let mut m = write_in(SECURE, FPCCR, 0xC000_0000).unwrap();
    assert_eq!(peek(&mut m, FPCCR), 0xC000_0000);
}

// ---- the Security Attribution Unit ----

/// Sections D1.2.225 to D1.2.229: SAU_RBAR and SAU_RLAR are of the region in
/// SAU_RNR, of as many as SAU_TYPE tells.
#[test]
fn the_sau_keeps_its_regions_while_it_is_off() {
    let mut m = machine_in(SECURE, &[], &[]);
    assert_eq!((peek(&mut m, SAU_TYPE), peek(&mut m, SAU_CTRL)), (8, 0));
    for region in [0, 7] {
        poke(&mut m, SAU_RNR, region).unwrap();
        poke(&mut m, SAU_RBAR, 0x1000 * region).unwrap();
        poke(&mut m, SAU_RLAR, 0x1000 * region + 0xFE3).unwrap();
    }
    for region in [0, 7] {
        poke(&mut m, SAU_RNR, region).unwrap();
        assert_eq!(peek(&mut m, SAU_RNR), region);
        assert_eq!(peek(&mut m, SAU_RBAR), 0x1000 * region);
        assert_eq!(peek(&mut m, SAU_RLAR), 0x1000 * region + 0xFE3);
    }
    assert!(is_unpredictable(&poke(&mut m, SAU_RNR, 8)));
    for (addr, value) in [(SAU_CTRL, 4), (SAU_RNR, 0x100), (SAU_RLAR, 4)] {
        let fault = poke(&mut m, addr, value);
        assert!(matches!(fault, Err(ComponentFault::Unmodelled { .. })), "{addr:#x}");
    }
}

/// Section D1.2.226: bits \[4:0\] of SAU_RBAR are RES0. The Glossary leaves it
/// to the implementation whether such a bit keeps what is written. The boot ROM
/// of the RP2350, which runs on a Cortex-M33 r1p0, writes 0x4787 and panics
/// unless it reads 0x4780.
#[test]
fn the_reserved_bits_of_sau_rbar_read_as_zero_whatever_is_written() {
    let mut m = machine_in(SECURE, &[], &[]);
    poke(&mut m, SAU_RBAR, 0x4787).unwrap();
    assert_eq!(peek(&mut m, SAU_RBAR), 0x4780);
}

/// Section D1.2.229: without regions "SAU_CTRL.ENABLE behaves as RAZ/WI", and
/// so do SAU_RNR, SAU_RBAR and SAU_RLAR.
#[test]
fn an_sau_without_regions_cannot_be_enabled() {
    let mut m = machine_in(Security::Secure { sau_regions: 0, idau: |_, _| NO_REGION }, &[], &[]);
    for addr in [SAU_CTRL, SAU_TYPE, SAU_RNR, SAU_RBAR, SAU_RLAR] {
        poke(&mut m, addr, 1).unwrap();
        assert_eq!(peek(&mut m, addr), 0, "{addr:#x}");
    }
}

/// Section D1.2.232: SFSR has no bit set at reset, and SFAR "resets to an
/// UNKNOWN value" (section D1.2.231), which faults here until it is written.
#[test]
fn sfsr_is_clear_and_sfar_is_unknown_at_reset() {
    assert_eq!(kept(SFSR, 0xFF), 0);
    assert!(matches!(read_in(SECURE, SFAR), Err(ComponentFault::Unmodelled { .. })));
    assert_eq!(kept(SFAR, 0x1234_5678), 0x1234_5678);
}

// ---- the Non-secure alias ----

/// 100230 0004-00 section B2.1: from the Non-secure state "the entire alias
/// space is RAZ/WI". Without the extension nothing is there.
#[test]
fn the_non_secure_alias_reads_as_zero_from_the_non_secure_state() {
    for addr in [0xE002_E000, VTOR_NS, CPACR_NS, 0xE002_EFFC] {
        let mut m = write_in(Security::NonSecure, addr, 0x00F0_0000).unwrap();
        assert_eq!(peek(&mut m, CPACR), 0);
        assert_eq!(read_in(Security::NonSecure, addr), Ok(0));
        assert_eq!(
            read_in(Security::Absent, addr).err(),
            unmodelled("the private peripheral bus outside the System Control Space")
        );
    }
}

/// Section B8.3, R_CFPK: Secure software sees the Non-secure state's registers
/// there, which are not its own.
#[test]
fn secure_software_sets_up_the_registers_of_the_non_secure_state() {
    let code = code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1]\n ldr r2, [r1]\n ldr r4, [r3]"));
    for (alias, own, value) in
        [(CPACR_NS, CPACR, 0x00F0_0000), (VTOR_NS, VTOR, FLASH_BASE + 0x0100_0000)]
    {
        let mut before = machine_in(SECURE, &[], &[]);
        let m = run_in(SECURE, &code, |m| {
            (m.cpu.r[0], m.cpu.r[1], m.cpu.r[3]) = (value, alias, own);
        })
        .unwrap();
        assert_eq!((m.cpu.r[2], m.cpu.r[4]), (value, peek(&mut before, own)));
    }
    assert!(is_unpredictable(&write_in(SECURE, VTOR_NS, 0x40)));
    // A register without a model names itself.
    let what = "the core's DHCSR of the Non-secure state";
    assert_eq!(read_in(SECURE, 0xE002_EDF0).err(), unmodelled(what));
    assert_eq!(write_in(SECURE, 0xE002_EDF0, 0).err(), unmodelled(what));
}

/// Section D1.2.14, for CPACR and its alias: "Unprivileged accesses generate a
/// fault."
#[test]
fn an_unprivileged_access_to_the_non_secure_alias_faults() {
    let ldrt = code(thumb_asm!(cpu = "cortex-m33", "ldrt r0, [r1]"));
    for security in [Security::NonSecure, SECURE] {
        let fault = run_in(security, &ldrt, |m| m.cpu.r[1] = CPACR_NS).err();
        assert!(matches!(fault, Some(ComponentFault::HardFault { pc: CODE, .. })));
    }
}

// ---- special registers ----

/// Sections C2.4.125 and C2.4.126: Secure software has the stack pointers,
/// their limits and CONTROL of the Non-secure state, apart from its own. SP_NS
/// is the one of them that CONTROL_NS.SPSEL selects.
#[test]
fn secure_software_sets_up_the_special_registers_of_the_non_secure_state() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "
        msr msp_ns, r0
        msr psp_ns, r1
        msr msplim_ns, r2
        msr psplim_ns, r3
        mrs r4, sp_ns
        movs r5, #3
        msr control_ns, r5
        mrs r5, sp_ns
        msr sp_ns, r6
        mrs r6, psp_ns
        mrs r7, msp_ns
        mrs r8, msplim_ns
        mrs r9, psplim_ns
        mrs r10, control_ns
        mrs r11, control
        mrs r12, psp
        "
    ));
    let m = run_in(SECURE, &code, |m| {
        m.cpu.r[..4].copy_from_slice(&[0x2000_1003, 0x2000_2003, 0x2000_0107, 0x2000_020F]);
        m.cpu.r[6] = 0x2000_1F03;
    })
    .unwrap();
    assert_eq!(
        m.cpu.r[4..],
        [0x2000_1000, 0x2000_2000, 0x2000_1F00, 0x2000_1000, 0x2000_0100, 0x2000_0208, 3, 0, 0]
    );
    assert_eq!(m.cpu.sp(), STACK_TOP);
}

/// Section C2.4.125: "Access to a register ending in _NS in Non-secure state
/// is RAZ/WI."
#[test]
fn the_non_secure_registers_read_as_zero_from_the_non_secure_state() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "msr msp_ns, r0\n msr primask_ns, r0\n mrs r1, msp_ns\n mrs r2, sp_ns\n mrs r3, primask_ns"
    ));
    let m = run_in(Security::NonSecure, &code, |m| m.cpu.r = [9; 13]).unwrap();
    assert_eq!(m.cpu.r[1..4], [0; 3]);
    assert_eq!((m.cpu.sp(), m.cpu.primask), (STACK_TOP, false));
}

/// Section C2.4.125: SYSm 0b10010010, BASEPRI_MAX of the Non-secure state, and
/// 0b10001100 are UNPREDICTABLE.
#[test]
fn a_non_secure_register_that_does_not_exist_is_unpredictable() {
    // MRS R0, <SYSm>.
    for sysm in [0x80, 0x8C, 0x92, 0x95, 0x99] {
        for security in [Security::NonSecure, SECURE] {
            assert!(is_unpredictable(&run_in(security, &[0xF3EF, 0x8000 | sysm], |_| {})));
        }
    }
}

/// Sections C2.4.125 and C2.4.126: Secure software reads and writes the masks
/// of the Non-secure state, which are not its own.
#[test]
fn secure_software_sets_the_masks_of_the_non_secure_state() {
    let code = code(thumb_asm!(
        cpu = "cortex-m33",
        "
        msr basepri_ns, r0
        msr primask_ns, r0
        msr faultmask_ns, r0
        mrs r1, basepri_ns
        mrs r2, primask_ns
        mrs r3, faultmask_ns
        mrs r4, basepri
        mrs r5, primask
        mrs r6, faultmask
        "
    ));
    let masks = |value| run_in(SECURE, &code, |m| m.cpu.r[0] = value).unwrap().cpu.r;
    assert_eq!(masks(0x35)[1..7], [0x30, 1, 1, 0, 0, 0]);
    assert_eq!(masks(0x44)[1..7], [0x40, 0, 0, 0, 0, 0]);
}

/// Section C2.4.126: FAULTMASK_NS too is only set "if ExecutionPriority() >
/// -1".
#[test]
fn faultmask_ns_cannot_be_set_at_priority_minus_one() {
    let main = code(thumb_asm!(
        cpu = "cortex-m33",
        "msr faultmask, r0\n msr faultmask_ns, r0\n mrs r1, faultmask_ns"
    ));
    let m = run_in(SECURE, &main, |m| m.cpu.r[..2].fill(1)).unwrap();
    assert_eq!(m.cpu.r[1], 0);
}

/// Section C2.4.126: MSR SP_NS "is subject to SP limit check. If a STKOF
/// UsageFault is generated then it can target either the Secure or Non-secure
/// state". That of the Non-secure state is disabled here, and so escalates to
/// the Secure HardFault.
#[test]
fn sp_ns_below_its_limit_overflows_the_stack_of_the_non_secure_state() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr msplim_ns, r0\n msr sp_ns, r1"));
    let run = |sp, faultmask_ns, ccr| {
        let mut m = machine_in(SECURE, &main, &[]);
        poke_ns(&mut m, CCR, ccr);
        m.cpu.r[..2].copy_from_slice(&[0x2000_0100, sp]);
        m.cpu.security_state_change();
        m.cpu.special_register_write(FAULTMASK, faultmask_ns);
        m.cpu.security_state_change();
        m.step().unwrap();
        m.step().unwrap();
        m
    };
    assert_eq!(run(0x2000_0100, 0, 0x201).cpu.pc, MAIN + 2 * main.len() as u32);
    let mut m = run(0x2000_00FC, 0, 0x201);
    assert_eq!((m.cpu.pc, m.cpu.is_secure()), (handler(HARD_FAULT), true));
    assert_eq!((peek_ns(&mut m, CFSR), peek(&mut m, CFSR)), (STKOF, 0));
    assert_eq!(peek(&mut m, HFSR), FORCED);
    // CCR_NS.STKOFHFNMIGN lifts the limit at a negative priority that the
    // Non-secure state asks for (section E2.1.432, ViolatesSPLim()).
    assert_eq!(run(0x2000_00FC, 1, 0x601).cpu.pc, MAIN + 2 * main.len() as u32);
    assert_eq!(run(0x2000_00FC, 1, 0x201).cpu.pc, handler(HARD_FAULT));
    assert_eq!(run(0x2000_00FC, 0, 0x601).cpu.pc, handler(HARD_FAULT));
}

// ---- instructions ----

/// Sections C2.4.27 and C2.4.29: in Secure state BXNS and BLXNS go to
/// Non-secure state if bit 0 of the address is clear. Otherwise they are BX and
/// BLX.
#[test]
fn bxns_and_blxns_with_bit_0_set_stay_in_secure_state() {
    let bxns = code(thumb_asm!(cpu = "cortex-m33", "bxns r0\n udf #0"));
    let blxns = code(thumb_asm!(cpu = "cortex-m33", "blxns r0\n udf #0"));
    for (code, lr) in [(bxns, 0xFFFF_FFFF), (blxns, CODE + 3)] {
        let m = run_in(SECURE, &code, |m| m.cpu.r[0] = end(&code) | 1).unwrap();
        assert_eq!(m.cpu.lr, lr);
        let why = "an undefined instruction";
        let fault = run_in(Security::NonSecure, &code, |m| m.cpu.r[0] = end(&code) | 1).err();
        assert_eq!(fault, Some(ComponentFault::HardFault { pc: CODE, why }));
    }
}

/// Section C2.4.180: SG changes nothing in Secure state, nor in Non-secure
/// memory.
#[test]
fn sg_does_nothing_within_a_state() {
    let sg = code(thumb_asm!(cpu = "cortex-m33", "sg"));
    for security in STATES {
        let m = run_in(security, &sg, |m| m.cpu.lr = 0x0800_0001).unwrap();
        assert_eq!((m.cpu.lr, m.cpu.r), (0x0800_0001, [0; 13]));
    }
}

/// Section E2.1.408, TTResp(): S, bit 22, and the IDAU's region in bits 31:24
/// with IRVALID, bit 23, are for Secure software only, also unprivileged. The
/// core's own registers are in no region (section E2.1.366).
#[test]
fn tt_tells_secure_software_of_the_security_of_an_address() {
    let tt = code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n isb\n tt r0, r1"));
    let response = |security, addr, control| {
        let m = run_in(security, &tt, |m| (m.cpu.r[1], m.cpu.r[3]) = (addr, control));
        m.unwrap().cpu.r[0]
    };
    for (addr, region) in [(0x1000_0000, 0x0180_0000), (0x5000_0000, 0x0580_0000), (CPACR, 0)] {
        assert_eq!(response(SECURE, addr, 0), 0x004C_0000 | region);
        assert_eq!(response(SECURE, addr, 1), 0x0040_0000 | region);
        assert_eq!(response(Security::NonSecure, addr, 0), 0x000C_0000);
        assert_eq!(response(Security::NonSecure, addr, 1), 0);
    }
    let without_idau = Security::Secure { sau_regions: 8, idau: |_, _| NO_REGION };
    assert_eq!(response(without_idau, 0x1000_0000, 0), 0x004C_0000);
}

/// Section C2.4.254: TTA and TTAT ask the MPU of the Non-secure state, which is
/// off. They are UNDEFINED in Non-secure state.
#[test]
fn tta_and_ttat_ask_the_mpu_of_the_non_secure_state() {
    let tta = code(thumb_asm!(cpu = "cortex-m33", "tta r0, r1\n ttat r2, r1"));
    // The Secure MPU is on, and permits only what its one region has.
    let setup = |m: &mut M33| {
        poke(m, 0xE000_EDC0, 0x44).unwrap();
        poke(m, 0xE000_ED9C, FLASH_BASE).unwrap();
        poke(m, 0xE000_EDA0, FLASH_BASE + 0xFE1).unwrap();
        poke(m, 0xE000_ED94, 1).unwrap();
        m.cpu.r[1] = 0x1000_0000;
    };
    let m = run_in(SECURE, &tta, setup).unwrap();
    assert_eq!((m.cpu.r[0], m.cpu.r[2]), (0x01CC_0000, 0x01CC_0000));
    let why = "an undefined instruction";
    let fault = run_in(Security::NonSecure, &tta, |_| {}).err();
    assert_eq!(fault, Some(ComponentFault::HardFault { pc: CODE, why }));
}

/// Sections C2.4.367 and C2.4.368: in Secure state VLSTM and VLLDM do nothing
/// while CONTROL.SFPA is clear. They are UNDEFINED in Non-secure state.
#[test]
fn vlstm_and_vlldm_do_nothing_without_secure_floating_point_state() {
    let cases: [&[u8]; 2] = [
        thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlstm r0"),
        thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlldm r0"),
    ];
    for code in cases.map(code) {
        let m = run_in(SECURE, &code, |m| m.cpu.r[0] = 1).unwrap();
        assert_eq!(m.cpu.control(), 0);
        let why = "an undefined instruction";
        let fault = run_in(Security::NonSecure, &code, fpu_permit).err();
        assert_eq!(fault, Some(ComponentFault::HardFault { pc: CODE, why }));
        assert!(is_unpredictable(&run_in(SECURE, &[code[0] | 0xF, code[1]], |_| {})));
        assert!(is_unpredictable(&run_in(SECURE, &[code[0], code[1] | 1], |_| {})));
    }
}

// ---- the floating-point state ----

/// Section E2.1.127, ExecuteFPCheck(): in Secure state the first floating-point
/// instruction sets CONTROL.SFPA, bit 3, with FPCA, and loads FPSCR from
/// FPDSCR if either was clear.
#[test]
fn a_floating_point_instruction_sets_sfpa_in_secure_state() {
    let vmov = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0"));
    for (security, control) in STATES.into_iter().zip([4, 4, 0xC]) {
        let m = run_in(security, &vmov, fpu_permit).unwrap();
        assert_eq!(m.cpu.control(), control);
    }
    let with_fpca =
        code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n msr control, r1\n vmov s0, r0"));
    for (control, fpscr) in [(4, 0), (0xC, 0x9F)] {
        let m = run_in(SECURE, &with_fpca, |m| {
            fpu_permit(m);
            (m.cpu.r[1], m.cpu.fpscr) = (control, 0x9F);
        })
        .unwrap();
        assert_eq!((m.cpu.control(), m.cpu.fpscr), (0xC, fpscr));
    }
}

/// Section C2.4.126: Secure software writes SFPA with MSR, also unprivileged.
/// It is RAZ/WI from Non-secure state, and without the FPU.
#[test]
fn msr_writes_sfpa_in_secure_state() {
    let msr =
        code(thumb_asm!(cpu = "cortex-m33", "msr control, r0\n msr control, r1\n mrs r2, control"));
    let write = |m: &mut M33| (m.cpu.r[0], m.cpu.r[1]) = (1, 8);
    for (security, control) in STATES.into_iter().zip([1, 1, 9]) {
        assert_eq!(run_in(security, &msr, write).unwrap().cpu.r[2], control);
    }
    let mut m = machine_with(Config { fpu: false, ..config(SECURE) }, &msr);
    write(&mut m);
    assert_eq!(finish(m, &msr).unwrap().cpu.r[2], 1);
}

/// Sections E2.1.335, PushStack(), and E2.1.330, PopStack(): bit 20 of the
/// stacked xPSR keeps CONTROL.SFPA, which is clear in the handler.
#[test]
fn an_exception_keeps_sfpa_in_the_stacked_xpsr() {
    let main = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0\n svc #0"));
    for (security, exc_return, sfpa) in
        [(Security::NonSecure, TO_THREAD_WITH_FP, 0), (SECURE, SECURE_TO_THREAD_WITH_FP, 1 << 20)]
    {
        let mut m = machine_in(security, &main, &[(SVCALL, &bx_lr())]);
        fpu_permit(&mut m);
        run_to(&mut m, OWN_HANDLERS);
        assert_eq!((m.cpu.lr, m.cpu.control()), (exc_return, 0));
        assert_eq!(stacked(&m, 7) & 1 << 20, sfpa);
        m.step().unwrap();
        assert_eq!(m.cpu.control(), 4 | sfpa >> 17);
    }
}

/// Section E2.1.418, UpdateFPCCR(): SFRDY, bit 7, is set if SecureFault is
/// enabled and more urgent than the interrupted code.
#[test]
fn lazy_stacking_records_whether_a_secure_fault_could_be_taken() {
    let main = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0\n svc #0"));
    for (shcsr, basepri, sfrdy) in [(0, 0, 0), (1 << 19, 0, 1 << 7), (1 << 19, 0x20, 0)] {
        let mut m = machine_in(SECURE, &main, &[]);
        fpu_permit(&mut m);
        poke(&mut m, SHCSR, shcsr).unwrap();
        poke(&mut m, SHPR1, 0x4000_0000).unwrap();
        m.cpu.special_register_write(17, basepri);
        run_to(&mut m, handler(SVCALL));
        assert_eq!(peek(&mut m, FPCCR) & 1 << 7, sfrdy);
        // The other bits of the Secure state are not touched.
        assert_eq!(peek(&mut m, FPCCR) & 1 << 2, 1 << 2);
    }
}

/// Section E2.1.335, PushStack(): "if HaveSecurityExt() && lspact == '1'" an
/// entry that has floating-point state to stack raises an LSERR SecureFault,
/// which a core that stays in Non-secure state has no model of.
#[test]
fn an_entry_with_a_lazy_save_outstanding_raises_lserr() {
    let run = |security| {
        let mut m = machine_in(security, &svc(), &[]);
        let fpccr = peek(&mut m, FPCCR);
        poke(&mut m, FPCCR, fpccr | 1).unwrap();
        m.cpu.special_register_write(20, 4);
        m
    };
    let fault = run_to_fault(&mut run(Security::NonSecure));
    assert!(matches!(fault, ComponentFault::Unsupported { .. }), "{fault:?}");
    let mut m = run(SECURE);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, peek(&mut m, SFSR), peek(&mut m, HFSR)), (HARD_FAULT, 1 << 7, FORCED));
    // The SVC is taken as the HardFault returns. The frame has the room, but
    // nothing is there.
    assert!(m.cpu.scs.nvic.is_pending(SVCALL));
    assert_eq!((m.cpu.sp(), m.cpu.lr), (STACK_TOP - 0x68, SECURE_TO_THREAD_WITH_FP));
    assert_eq!((stacked(&m, 6), stacked(&m, 8)), (MAIN + 2, 0));
}

// ---- revisions and options ----

/// SDEN-756493 v14, erratum 937163, "Present in r0p0, r0p1, r0p2 and r0p3.
/// Fixed in r0p4": a return from a handler that is not active clears the
/// floating-point state, if it would have unstacked it, on a core with the FPU
/// and the Security Extension.
#[test]
fn a_return_from_an_inactive_handler_clears_the_fp_state_up_to_r0p3() {
    let run = |security, cpuid, cpacr, lspact, exc_return| {
        let config = Config { cpuid, ..config(security) };
        let mut m = machine_with_handlers_and(config, &svc(), &[(SVCALL, &bx_lr())]);
        m.step().unwrap();
        cpacr_set(&mut m, cpacr);
        // SVCall is no longer active.
        poke(&mut m, SHCSR, USGFAULTENA).unwrap();
        let fpccr = peek(&mut m, FPCCR);
        poke(&mut m, FPCCR, fpccr | lspact).unwrap();
        (m.cpu.s, m.cpu.fpscr, m.cpu.lr) = ([5; 32], 0x9F, exc_return);
        run_to(&mut m, handler(USAGE_FAULT));
        assert!(m.cpu.s[16..].iter().all(|&s| s == 5));
        match (m.cpu.s[0], m.cpu.s[15], m.cpu.fpscr) {
            (0, 0, 0) => true,
            (5, 5, 0x9F) => false,
            state => panic!("{state:?}"),
        }
    };
    let (r0p3, r0p4) = (cpuid::CORTEX_M33_R0P3, cpuid::CORTEX_M33_R0P4);
    let r1p0 = cpuid::CORTEX_M33_R1P0;
    let on = 0x00F0_0000;
    for (security, exc_return) in
        [(Security::NonSecure, TO_THREAD_WITH_FP), (SECURE, SECURE_TO_THREAD_WITH_FP)]
    {
        assert!(run(security, r0p3, on, 0, exc_return));
        assert!(!run(security, r0p4, on, 0, exc_return));
        assert!(!run(security, r1p0, on, 0, exc_return));
        // Without access to the FPU, with the state still in the registers,
        // and with a standard frame.
        assert!(!run(security, r0p3, 0, 0, exc_return));
        assert!(!run(security, r0p3, on, 1, exc_return));
        assert!(!run(security, r0p3, on, 0, exc_return | 1 << 4));
    }
    assert!(!run(Security::Absent, r0p3, on, 0, TO_THREAD_WITH_FP));
}

/// UM11126 rev 2.8 section 1.7: the LPC55S69's second Cortex-M33 has no FPU,
/// DSP extension, MPU or Security Extension. An exception's frame is the
/// standard one, and what it does not have faults or reads as zero.
#[test]
fn a_core_can_be_without_every_extension() {
    let config = Config {
        cpuid: cpuid::CORTEX_M33_R0P3,
        dsp: false,
        fpu: false,
        mpu_regions: 0,
        ..config(Security::Absent)
    };
    let mut m = machine_with_handlers_and(config, &svc(), &[(SVCALL, &bx_lr())]);
    // MPU_TYPE, CPACR, FPCCR and MVFR0.
    for addr in [0xE000_ED90, CPACR, FPCCR, 0xE000_EF40] {
        poke(&mut m, addr, u32::MAX).unwrap();
        assert_eq!(peek(&mut m, addr), 0, "{addr:#x}");
    }
    m.step().unwrap();
    assert_eq!(m.cpu.lr, TO_THREAD);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (0, MAIN + 2));
}
