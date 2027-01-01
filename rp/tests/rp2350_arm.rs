//! The RP2350 with a Cortex-M33: what the chip adds to the core, and the choice
//! between it and the Hazard3. The boot ROM is one of the test's own, which
//! starts a program in the SRAM on either.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8, if no other document is named.

use microsim_arm::Size::Word;
use microsim_asm::{riscv_asm, thumb_asm};
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{ComponentFault, FindingKind};
use microsim_loader::{EM_ARM, EM_RISCV, elf_parse};
use microsim_rp::rp2350::{Architecture, Config, Param, Standalone, Stop, device};

use crate::rp2350::{CLR, SRAM, fault, rom_to};
use crate::rp2350_gpio::{host_add, pin_use};

/// The stack of the Cortex-M33 after reset.
const STACK: u32 = SRAM + 0x8000;

const RESETS: u32 = 0x4002_0000;
/// The bits of IO_BANK0, PADS_BANK0 and TIMER0 (table 545).
const IN_USE: u32 = 1 << 6 | 1 << 9 | 1 << 23;

const PSM_WDSEL: u32 = 0x4001_8008;
/// Every stage (table 564).
const ALL: u32 = 0x1FF_FFFF;
const WATCHDOG_CTRL: u32 = 0x400D_8000;
const TRIGGER: u32 = 1 << 31;

const ARCHSEL: u32 = 0x4012_0158;
const ARCHSEL_STATUS: u32 = 0x4012_015C;

/// Thumb instructions, linked at the start of the SRAM.
macro_rules! thumb {
    ($text:literal) => {
        thumb_asm!(cpu = "cortex-m33", base = "0x20000000", $text)
    };
}

/// Where the Cortex-M33 starts in [`either_rom`].
const ENTRY: usize = 0x200;

/// A ROM in which a Cortex-M33 as core 0 jumps to the start of the SRAM, and a
/// Hazard3 to 0x2000_1000, as in [`rom_to`]. Core 1 sleeps.
pub(crate) fn either_rom() -> Vec<u8> {
    let program = [
        0x20D0, // movs r0, #0xD0
        0x0600, // lsls r0, r0, #24
        0x6800, // ldr r0, [r0], which is CPUID
        0xB908, // cbnz r0, 1f
        0xF8DF, 0xF004, // ldr pc, 2f
        0xBF30, // 1: wfi
        0xE7FD, // b 1b
        1, 0x2000, // 2: .word 0x20000001
    ];
    // lui t0, 0x20001.
    let mut rom = rom_to(0x2000_12B7);
    rom[..4].copy_from_slice(&STACK.to_le_bytes());
    rom[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    for (half, at) in program.iter().zip((ENTRY..).step_by(2)) {
        rom[at..at + 2].copy_from_slice(&u16::to_le_bytes(*half));
    }
    rom
}

fn config() -> Config {
    Config::new(device(), &either_rom()).part("RP2350A").params(Param::Typical)
}

/// The chip with `elf` in its SRAM, and the peripherals that the tests use out
/// of reset.
fn with(elf: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.write(RESETS + CLR, Word, IN_USE).unwrap();
    mcu
}

/// The chip after it ran the program to its `b .`.
pub(crate) fn run(elf: &[u8]) -> Standalone {
    let mut mcu = with(elf);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    mcu
}

/// The registers of the chip's Cortex-M33.
pub(crate) fn r(mcu: &Standalone) -> [u32; 13] {
    let cpu = mcu.cpu.cortex_m33().expect("the Cortex-M33 is in the socket");
    cpu.r[..13].try_into().unwrap()
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

// ---- the core ----

/// Section 3.9: "The default is Arm" on a chip as it is sold. Table 206: CPUID
/// has VARIANT 1, PARTNO 0xD21 and REVISION 0. Section 8.5: SYST_CALIB has
/// "the hardwired value of 100,000".
#[test]
fn a_chip_as_it_is_sold_starts_with_a_cortex_m33_r1p0() {
    let mut mcu = run(thumb!(
        "
        ldr r0, =0xE000ED00
        ldr r1, [r0]
        ldr r0, =0xE000E01C
        ldr r2, [r0]
        b .
        "
    ));
    assert_eq!(mcu.cpu.architecture(), Architecture::Arm);
    assert!(mcu.cpu.hazard3().is_none());
    assert_eq!(r(&mcu)[1..3], [0x411F_D210, 100_000]);
    assert_eq!([ARCHSEL, ARCHSEL_STATUS].map(|register| read(&mut mcu, register)), [0; 2]);
}

/// DDI 0553B.z section D1.2.59: CYCCNT counts the clock, so eight more NOPs
/// take 8 more cycles. Table 149 of the data sheet has a reset value for
/// DWT_CTRL that says that there is no cycle counter, 0x73741824. That is
/// 0x4000_0000 in decimal, which says that there is one, and four comparators.
#[test]
fn the_dwt_counts_cycles() {
    let mcu = run(thumb!(
        "
        ldr r0, =0xE000EDFC
        mov r1, #1 << 24
        str r1, [r0]
        ldr r0, =0xE0001000
        ldr r1, [r0]
        add r2, r1, #1
        str r2, [r0]
        ldr r2, [r0, #4]
        .rept 2
        nop
        .endr
        ldr r3, [r0, #4]
        .rept 10
        nop
        .endr
        ldr r4, [r0, #4]
        subs r4, r3
        subs r3, r2
        subs r2, r4, r3
        b .
        "
    ));
    assert_eq!(r(&mcu)[1..3], [0x4000_0000, 8]);
}

/// Section 8.5: the SysTicks count a tick from the tick generators, or the
/// processor's clock. The former has no model.
#[test]
fn a_systick_on_its_tick_generator_stops_the_run() {
    let mut mcu = with(thumb!(
        "
        ldr r0, =0xE000E010
        movs r1, #1
        str r1, [r0]
        b .
        "
    ));
    assert!(matches!(fault(mcu.run(100)), ComponentFault::Unmodelled { .. }));
}

/// Section 2.1.6: the SRAM supports exclusive accesses, and the Pico SDK sets
/// EXTEXCLALL of ACTLR for them.
#[test]
fn an_exclusive_store_to_the_sram_succeeds_with_extexclall() {
    let mcu = run(thumb!(
        "
        ldr r0, =0xE000E008
        mov r1, #0x20000000
        str r1, [r0]
        ldr r0, =0x20001000
        movs r3, #7
        ldrex r1, [r0]
        strex r2, r3, [r0]
        ldr r4, [r0]
        b .
        "
    ));
    assert_eq!((r(&mcu)[2], r(&mcu)[4]), (0, 7));
}

// ---- the coprocessors ----

/// Section 3.6.1: `gpioc_bit_oe_put` and `gpioc_bit_out_xor`, each of which the
/// core does in one instruction.
#[test]
fn the_gpioc_drives_a_pin() {
    let mut mcu = with(thumb!(
        "
        ldr r0, =0xE000ED88
        movs r1, #3
        str r1, [r0]
        dsb
        isb
        movs r0, #2
        movs r1, #1
        mcrr p0, #4, r0, r1, c4
        mcr p0, #5, r0, c0, c0
        b .
        "
    ));
    pin_use(&mut mcu, 2, 5);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.nets().level(mcu.pad("GPIO2").unwrap()), Level::High);
}

/// Table 117, "Assembly code sequence to implement a callable double-precision
/// addition": 1.5 and 2.25 are 3.75.
#[test]
fn the_dcp_adds_doubles_as_the_datasheets_program_does() {
    let mcu = run(thumb!(
        "
        ldr r0, =0xE000ED88
        mov r1, #0x300
        str r1, [r0]
        dsb
        isb
        movs r0, #0
        ldr r1, =0x3FF80000
        movs r2, #0
        ldr r3, =0x40020000
        mcrr p4, #1, r0, r1, c0
        mcrr p4, #1, r2, r3, c1
        cdp p4, #0, c0, c0, c1, #0
        cdp p4, #1, c0, c0, c1, #0
        cdp p4, #8, c0, c0, c0, #1
        mrrc p4, #1, r0, r1, c0
        b .
        "
    ));
    let sum = u64::from(r(&mcu)[1]) << 32 | u64::from(r(&mcu)[0]);
    assert_eq!(f64::from_bits(sum), 3.75);
}

/// Section 3.6.3: an instruction of the RCP that fails its check is an NMI. The
/// run stops there with a finding.
#[test]
fn a_check_of_the_rcp_that_fails_is_a_finding() {
    let mut mcu = with(thumb!(
        "
        ldr r0, =0xE000ED88
        mov r1, #0xC000
        str r1, [r0]
        dsb
        isb
        mcrr p7, #8, r0, r1, c0
        mcrr p7, #8, r0, r1, c1
        ldr r0, =0xA500A500
        mcr p7, #2, r0, c0, c0, #0
        movs r4, #1
        mcr p7, #3, r0, c0, c0, #1
        b .
        "
    ));
    let ComponentFault::Finding { kind, .. } = fault(mcu.run(2_000)) else { panic!("no finding") };
    assert_eq!((kind, r(&mcu)[4]), (FindingKind::Assertion, 1));
}

// ---- the resets, and the choice of the architecture ----

/// Table 209, SYSRESETREQ: it "resets only the core on which SYSRESETREQ is
/// asserted, and not the wider system". GPIO_OUT of the SIO and ARCHSEL stay.
#[test]
fn sysresetreq_resets_the_core_alone() {
    let mut mcu = run(thumb!(
        "
        ldr r0, =0x20001000
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        cmp r1, #2
        beq 1f
        ldr r2, =0xD0000010
        movs r3, #4
        str r3, [r2]
        ldr r2, =0xE000ED0C
        ldr r3, =0x05FA0004
        dsb
        str r3, [r2]
        b .
    1:  b 1b
        "
    ));
    assert_eq!(r(&mcu)[1], 2);
    // The registers of the core do not hold what the first run left.
    assert_eq!(read(&mut mcu, 0xD000_0010), 4);
    assert_eq!(mcu.chip.last_reset(), None);
}

/// The program of a Hazard3, which counts its starts at 0x2000_2000.
fn riscv_load(mcu: &mut Standalone) {
    let program = riscv_asm!(
        base = "0x20001000",
        "
        lui a0, 0x20002
        lw a1, 0(a0)
        addi a1, a1, 1
        sw a1, 0(a0)
        j .
        "
    );
    mcu.load(&elf_parse(program, EM_RISCV).unwrap()).unwrap();
}

/// Section 3.9: "processors sample the current value of the ARCHSEL register
/// when their warm reset is released". Table 1475: bit 0 of ARCHSEL_STATUS is
/// that of core 0, and core 1 is not reset.
#[test]
fn a_reset_of_the_core_alone_switches_its_architecture() {
    let mut mcu = with(thumb!(
        "
        ldr r2, =0x40120158
        movs r3, #3
        str r3, [r2]
        ldr r4, [r2, #4]
        ldr r0, =0x20002004
        str r4, [r0]
        ldr r2, =0xE000ED0C
        ldr r3, =0x05FA0004
        dsb
        str r3, [r2]
        b .
        "
    ));
    riscv_load(&mut mcu);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.architecture(), Architecture::RiscV);
    assert!(mcu.cpu.cortex_m33().is_none());
    // Until its reset the Cortex-M33 ran on.
    assert_eq!(read(&mut mcu, SRAM + 0x2004), 0);
    assert_eq!(read(&mut mcu, SRAM + 0x2000), 1);
    assert_eq!([ARCHSEL, ARCHSEL_STATUS].map(|register| read(&mut mcu, register)), [3, 1]);
}

/// Have the watchdog reset the chip, and run on for a few microseconds.
fn watchdog(mcu: &mut Standalone) {
    mcu.write(PSM_WDSEL, Word, ALL).unwrap();
    mcu.write(WATCHDOG_CTRL, Word, TRIGGER).unwrap();
    wait(mcu);
}

fn wait(mcu: &mut Standalone) {
    mcu.advance_to(mcu.now() + Time::from_us(10)).unwrap();
}

/// Section 3.9: "software can program the register before a watchdog reset to
/// implement a software-initiated switch between architectures". Section
/// 13.10, ARCHSEL: "reset by the earliest reset in the switched core power
/// domain", so the pin RUN brings back the default.
#[test]
fn a_watchdog_reset_switches_the_architecture_and_run_brings_back_the_default() {
    use Architecture::{Arm, RiscV};
    for (default, other) in [(Arm, RiscV), (RiscV, Arm)] {
        let mut mcu = Standalone::new(config().boot_arch(default)).unwrap();
        let count = thumb!("ldr r0, =0x20002004\nldr r1, [r0]\nadds r1, #1\nstr r1, [r0]\nb .");
        mcu.load(&elf_parse(count, EM_ARM).unwrap()).unwrap();
        riscv_load(&mut mcu);
        wait(&mut mcu);
        let starts = |mcu: &mut Standalone, architecture| {
            read(mcu, SRAM + if architecture == Arm { 0x2004 } else { 0x2000 })
        };
        assert_eq!(mcu.cpu.architecture(), default);
        assert_eq!((starts(&mut mcu, default), starts(&mut mcu, other)), (1, 0));

        for architecture in [other, default, other] {
            let archsel = if architecture == Arm { 0 } else { 3 };
            let before = starts(&mut mcu, architecture);
            mcu.write(ARCHSEL, Word, archsel).unwrap();
            watchdog(&mut mcu);
            assert_eq!(mcu.cpu.architecture(), architecture);
            assert_eq!(read(&mut mcu, ARCHSEL_STATUS), archsel);
            assert_eq!(starts(&mut mcu, architecture), before + 1);
        }

        let host = host_add(&mut mcu, "RUN");
        mcu.drive(host, Drive::Low);
        wait(&mut mcu);
        mcu.drive(host, Drive::High);
        wait(&mut mcu);
        assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::External));
        assert_eq!(mcu.cpu.architecture(), default);
        assert_eq!(starts(&mut mcu, default), 3);
    }
}

// ---- the NMI ----

/// Section 3.2.1: "the system IRQ signals can be routed to the Cortex-M33
/// non-maskable interrupt (NMI) input", by NMI_MASK0, which "is reset by a
/// processor warm reset" (table 369). Table 95: TIMER0_IRQ_0 is interrupt 0.
#[test]
fn an_interrupt_in_the_mask_is_an_nmi_until_the_core_is_reset() {
    let mut mcu = run(thumb!(
        "
        ldr r0, =0xE0080000
        ldr r5, [r0]
        ldr r6, =0x20001000
        ldr r7, [r6]
        cmp r7, #0
        bne 1f
        ldr r1, =0xE000ED08
        ldr r2, =vectors
        str r2, [r1]
        movs r1, #1
        str r1, [r0]
        ldr r4, [r0]
        str r4, [r6, #4]
        ldr r2, =0x400B0044
        str r1, [r2]
    1:  b 1b
        .p2align 9
    vectors:
        .word 0x20008000, 0, nmi + 1
        .thumb_func
    nmi:
        mrs r3, IPSR
        str r3, [r6]
        ldr r2, =0xE000ED0C
        ldr r3, =0x05FA0004
        str r3, [r2]
        b .
        "
    ));
    assert_eq!([0x1000, 0x1004].map(|at| read(&mut mcu, SRAM + at)), [2, 1]);
    // After the reset that the handler asked for.
    assert_eq!(r(&mcu)[5..8], [0, 0x2000_1000, 2]);
}

// ---- ACCESSCTRL ----

/// Section 10.6.2: an access that ACCESSCTRL does not permit gets "a bus error"
/// "directly from the bus fabric". After reset CLOCKS is for privileged code,
/// and TIMER0 for unprivileged code too. DDI 0553B.z section D1.2.7: a BusFault
/// has PRECISERR, bit 9 of CFSR, and with BFARVALID, bit 15, its address in
/// BFAR.
#[test]
fn unprivileged_code_gets_a_bus_error_at_the_clocks() {
    let mcu = run(thumb!(
        "
        ldr r1, =0xE000ED08
        ldr r2, =vectors
        str r2, [r1]
        movs r7, #0
        movs r1, #1
        msr CONTROL, r1
        isb
        ldr r0, =0x400B0030
        ldr r6, [r0]
        movs r7, #1
        ldr r0, =0x40010030
        ldr r6, [r0]
        movs r7, #2
        b .
        .p2align 9
    vectors:
        .word 0x20008000, 0, 0, fault + 1
        .thumb_func
    fault:
        ldr r0, =0xE000ED28
        ldr r1, [r0]
        ldr r2, [r0, #0x10]
        b .
        "
    ));
    assert_eq!((r(&mcu)[7], r(&mcu)[1]), (1, PRECISE));
    assert_eq!(r(&mcu)[2], 0x4001_0030);
}

/// PRECISERR and BFARVALID of CFSR.
pub(crate) const PRECISE: u32 = 1 << 9 | 1 << 15;

/// Section 10.6, of ACCESSCTRL: "Writes with the upper 16 bits not equal to
/// 0xacce both fail and return a bus fault".
#[test]
fn a_bus_error_of_a_peripheral_is_a_bus_fault() {
    let mcu = run(thumb!(
        "
        ldr r1, =0xE000ED08
        ldr r2, =vectors
        str r2, [r1]
        ldr r0, =0x40060008
        movs r1, #1
        str r1, [r0]
        movs r7, #2
        b .
        .p2align 9
    vectors:
        .word 0x20008000, 0, 0, fault + 1
        .thumb_func
    fault:
        ldr r0, =0xE000ED28
        ldr r1, [r0]
        ldr r2, [r0, #0x10]
        b .
        "
    ));
    assert_eq!(r(&mcu)[1..3], [PRECISE, 0x4006_0008]);
}

/// The chip with `elf` in Non-secure state at 0x2000_1000, in a region that the
/// SAU gives it. On a HardFault CFSR is in r1 and BFAR in r2.
fn with_non_secure(elf: &[u8]) -> Standalone {
    let mut mcu = with(thumb!(
        "
        ldr r1, =0xE000ED08
        ldr r2, =vectors
        str r2, [r1]
        ldr r0, =0xE000EDD0
        movs r1, #0
        str r1, [r0, #8]
        ldr r1, =0x20001000
        str r1, [r0, #12]
        ldr r1, =0x20001FE1
        str r1, [r0, #16]
        movs r1, #1
        str r1, [r0]
        dsb
        isb
        ldr r0, =0x20001800
        msr MSP_NS, r0
        ldr r0, =0x20001000
        bxns r0
        .p2align 9
    vectors:
        .word 0x20008000, 0, 0, fault + 1
        .thumb_func
    fault:
        ldr r0, =0xE000ED28
        ldr r1, [r0]
        ldr r2, [r0, #0x10]
        b .
        "
    ));
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// Section 10.6.2: after reset a peripheral such as TIMER0 is for Secure code.
#[test]
fn non_secure_code_gets_a_bus_error_at_a_timer() {
    let mut mcu = with_non_secure(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x20001000",
        "
        movs r5, #1
        ldr r0, =0x400B0030
        ldr r6, [r0]
        movs r5, #2
        b .
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(r(&mcu)[5], 1);
    assert_eq!(r(&mcu)[1..3], [PRECISE, 0x400B_0030]);
}

/// Section 3.1.1: Non-secure code has a view of its own of the SIO, which has
/// no model.
#[test]
fn non_secure_code_at_the_sio_stops_the_run() {
    let mut mcu = with_non_secure(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x20001000",
        "ldr r0, =0xD0000004\nldr r5, [r0]\nb ."
    ));
    let what = "an access of Non-secure code to the SIO";
    assert_eq!(fault(mcu.run(10_000)), ComponentFault::Unmodelled { what });
}
