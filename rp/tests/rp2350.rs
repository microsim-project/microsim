//! The RP2350 with a Hazard3: programs in its SRAM, its address map and its
//! boot RAM. The boot ROM is one of the test's own, in which core 0 jumps to
//! the start of the SRAM.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::chip::BuildError;
use microsim_core::peripheral::Reset;
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size;
use microsim_rp::rp2350::{Architecture, Config, Mcu, Param, Standalone, Stop, device};

const ROM_SIZE: usize = 0x8000;
/// The "RISC-V Entry Point" of section 5.4.1.
const ENTRY: usize = 0x7DFC;
pub(crate) const SRAM: u32 = 0x2000_0000;

const BOOTRAM: u32 = 0x400E_0000;
const WRITE_ONCE0: u32 = BOOTRAM + 0x800;
const WRITE_ONCE1: u32 = BOOTRAM + 0x804;
const BOOTLOCK_STAT: u32 = BOOTRAM + 0x808;
const BOOTLOCK0: u32 = BOOTRAM + 0x80C;

/// The aliases for atomic access: table 2.
pub(crate) const XOR: u32 = 0x1000;
pub(crate) const SET: u32 = 0x2000;
pub(crate) const CLR: u32 = 0x3000;

const RA: usize = 1;
const SP: usize = 2;
const S0: usize = 8;
const S1: usize = 9;
const A0: usize = 10;
const A1: usize = 11;
const A2: usize = 12;

macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(base = "0x20000000", $text)
    };
}
pub(crate) use asm;

/// A ROM in which core 0 jumps to the start of the SRAM, and core 1 sleeps.
pub(crate) fn rom() -> Vec<u8> {
    rom_to(0x2000_02B7)
}

/// As [`rom`], but core 0 jumps to the address that the instruction `lui`,
/// which writes t0, has.
pub(crate) fn rom_to(lui: u32) -> Vec<u8> {
    let program = [
        0xF140_2373, // csrr t1, mhartid
        0x0003_1663, // bnez t1, 1f
        lui,
        0x0002_8067, // jr t0
        0x1050_0073, // 1: wfi
        0xFFDF_F06F, // j 1b
    ];
    let mut rom = vec![0; ROM_SIZE];
    for (word, at) in program.iter().zip((ENTRY..).step_by(4)) {
        rom[at..at + 4].copy_from_slice(&word.to_le_bytes());
    }
    rom
}

pub(crate) fn config() -> Config {
    let config = Config::new(device(), &rom()).part("RP2350A").params(Param::Typical);
    config.boot_arch(Architecture::RiscV)
}

pub(crate) fn chip() -> Standalone {
    Standalone::new(config()).unwrap()
}

/// The chip with `elf` in its SRAM.
pub(crate) fn with(elf: &[u8]) -> Standalone {
    let mut mcu = chip();
    mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    mcu
}

/// The chip after it ran the program to its `j .`.
pub(crate) fn run(elf: &[u8]) -> Standalone {
    let mut mcu = with(elf);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    mcu
}

/// The register x`register` of the chip's Hazard3.
pub(crate) fn x(mcu: &Standalone, register: usize) -> u32 {
    mcu.cpu.hazard3().expect("the Hazard3 is in the socket").x(register)
}

/// The fault in the chip that `result` is.
pub(crate) fn fault<T: std::fmt::Debug>(result: Result<T, Fault>) -> ComponentFault {
    match result {
        Err(Fault::Component { fault, .. }) => fault,
        other => panic!("no fault in a component: {other:?}"),
    }
}

/// The peripheral that `result` stopped in, and why.
pub(crate) fn in_peripheral<T: std::fmt::Debug>(
    result: Result<T, Fault>,
) -> (String, PeripheralFault) {
    match fault(result) {
        ComponentFault::Peripheral { peripheral, fault } => (peripheral, fault),
        other => panic!("not in a peripheral: {other:?}"),
    }
}

/// What `result` says is not modelled in a peripheral.
pub(crate) fn unmodelled<T: std::fmt::Debug>(result: Result<T, Fault>) -> (String, &'static str) {
    match in_peripheral(result) {
        (peripheral, PeripheralFault::Unmodelled { what }) => (peripheral, what),
        other => panic!("not unmodelled: {other:?}"),
    }
}

/// Section 5.4.1 has the RISC-V entry point at 0x7DFC of the boot ROM, and
/// section 4.2 the SRAM.
#[test]
fn a_program_in_the_sram_runs() {
    let mcu = run(asm!(
        "
        la a0, value
        lw a1, 0(a0)
        addi a1, a1, 1
        sw a1, 4(a0)
        lw a2, 4(a0)
        j .
        .p2align 2
    value:
        .word 41, 0
        "
    ));
    assert_eq!(x(&mcu, A2), 42);
}

/// Section 8.3.1: the ring oscillator has a "nominal 11 MHz" after reset.
#[test]
fn the_core_runs_at_the_frequency_of_the_ring_oscillator() {
    let mut mcu = with(asm!("1: addi a0, a0, 1\nj 1b"));
    mcu.run_until(Time::from_ms(1)).unwrap();
    assert!((11_000..11_010).contains(&mcu.cycles()), "{}", mcu.cycles());
}

#[test]
fn a_ring_oscillator_can_have_another_frequency() {
    let slow = config().params(Param::Minimum);
    let mut mcu = Standalone::new(slow).unwrap();
    mcu.load(&elf_parse(asm!("1: addi a0, a0, 1\nj 1b"), EM_RISCV).unwrap()).unwrap();
    mcu.run_until(Time::from_ms(1)).unwrap();
    assert!((4_600..4_610).contains(&mcu.cycles()), "{}", mcu.cycles());
}

#[test]
fn a_peripheral_without_a_model_stops_the_run_with_its_register() {
    let no_model = |register: &str, offset| PeripheralFault::NoModel {
        register: Some(register.into()),
        offset,
    };
    let read = with(asm!("lui a0, 0x400C0\nlw a1, 4(a0)")).run(100);
    assert_eq!(in_peripheral(read), ("HSTX_CTRL".into(), no_model("BIT0", 4)));
    let write = with(asm!("lui a0, 0xd0000\nsw a1, 0x1C0(a0)")).run(100);
    assert_eq!(in_peripheral(write), ("SIO".into(), no_model("TMDS_CTRL", 0x1C0)));
    // At the alias for the atomic clear.
    let clear = with(asm!("lui a0, 0x400C3\nsw a1, 4(a0)")).run(100);
    assert_eq!(in_peripheral(clear), ("HSTX_CTRL".into(), no_model("BIT0", 0x3004)));
}

/// Every peripheral of the description but those with a model, which are
/// checked, and the EPPB, which the Hazard3 does not reach.
#[test]
fn no_peripheral_without_a_model_answers() {
    let mut mcu = chip();
    let mut checked = 0;
    for peripheral in &device().peripherals {
        if peripheral.checked || peripheral.name == "EPPB" {
            continue;
        }
        let first = peripheral.registers.iter().find(|register| register.size == 32).unwrap();
        let stopped = in_peripheral(mcu.read(first.address, Size::Word));
        let offset = first.address - peripheral.base.unwrap();
        let expected = PeripheralFault::NoModel { register: Some(first.name.clone()), offset };
        assert_eq!(stopped, (peripheral.name.clone(), expected));
        checked += 1;
    }
    assert!(checked > 10, "{checked}");
}

/// Section 2.2: "Unmapped address ranges raise a bus error when accessed."
/// Section 2.2.7: at the Cortex-M33's private peripherals "RISC-V processors
/// will return a bus fault".
#[test]
fn an_address_that_is_not_listed_is_a_bus_error() {
    let mut mcu = chip();
    let unlisted = [
        // After the ROM and the SRAM.
        0x0000_8000,
        0x0FFF_FFFC,
        0x2008_2000,
        0x2FFF_FFFC,
        0x3000_0000,
        // Between the peripherals on the APB, and after them.
        0x4011_0000,
        0x4012_8000,
        0x4015_0000,
        0x4016_8000,
        0x5080_0000,
        0x6000_0000,
        0xD004_0000,
        // The PPB.
        0xE000_ED00,
        0xFFFF_FFFC,
    ];
    for addr in unlisted {
        let stopped = fault(mcu.read(addr, Size::Word));
        assert_eq!(stopped, ComponentFault::BadDataAddress { addr }, "{addr:#x}");
        let stopped = fault(mcu.write(addr, Size::Word, 0));
        assert_eq!(stopped, ComponentFault::BadDataAddress { addr }, "{addr:#x}");
    }
    // The EPPB, which the Cortex-M33 reaches.
    let addr = 0xE008_0000;
    let refused = ("EPPB".into(), PeripheralFault::BadDataAddress { addr });
    assert_eq!(in_peripheral(mcu.read(addr, Size::Word)), refused);
    assert_eq!(in_peripheral(mcu.write(addr, Size::Word, 0)), refused);
}

/// Table 378: cause 5, "A load failed a PMP check, or encountered a downstream
/// bus error."
#[test]
fn a_program_takes_a_bus_error_as_an_exception() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0xe000f
        lw a1, -0x300(a0)
        j .
        .p2align 2
    trap:
        csrr a1, mcause
        csrr a2, mtval
        li s0, 1
        j .
        "
    ));
    assert_eq!((x(&mcu, S0), x(&mcu, A1)), (1, 5));
}

/// The ends of table 11 and 12: 0x2008_2000 is SRAM_END.
#[test]
fn the_sram_has_520_kb() {
    let mut mcu = chip();
    for addr in [SRAM, 0x2008_1FFC] {
        mcu.write(addr, Size::Word, addr).unwrap();
        assert_eq!(mcu.read(addr, Size::Word), Ok(addr));
    }
}

/// Section 4.1: "Writing to the ROM has no effect, and no bus fault is
/// generated on write."
#[test]
fn a_write_to_the_boot_rom_has_no_effect() {
    let mcu = run(asm!(
        "
        lui a0, 8
        lw a1, -0x204(a0)
        sw zero, -0x204(a0)
        lw a2, -0x204(a0)
        j .
        "
    ));
    assert_eq!((x(&mcu, A1), x(&mcu, A2)), (0xF140_2373, 0xF140_2373));
}

#[test]
fn memory_without_a_model_stops_the_run() {
    let mut mcu = chip();
    let expected = [
        (0x4014_0000, "CORESIGHT_PERIPH", "a debug component of CoreSight"),
        (0xD002_0000, "SIO_NONSEC", "the Non-secure SIO"),
    ];
    for (addr, name, what) in expected {
        assert_eq!(unmodelled(mcu.read(addr, Size::Word)), (name.into(), what), "{addr:#x}");
    }
}

/// Tables 14 and 15 give where each peripheral starts, and not where it ends.
#[test]
fn an_address_between_the_ahb_peripherals_stops_the_run() {
    let mut mcu = chip();
    let gaps = [
        0x5000_8000,
        0x500F_FFFC,
        0x5010_1000,
        0x5011_8000,
        0x5070_8000,
        0x507F_FFFC,
        0xD000_1000,
        0xD001_FFFC,
        0xD002_1000,
        0xD003_FFFC,
    ];
    for addr in gaps {
        let expected = ("UNDESCRIBED".into(), "an address that the datasheet does not describe");
        assert_eq!(unmodelled(mcu.read(addr, Size::Word)), expected, "{addr:#x}");
    }
}

/// Section 4.3: "It is physically impossible to execute code from boot RAM."
#[test]
fn a_jump_to_the_boot_ram_raises_an_instruction_fault() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x400e0
        jr a0
        .p2align 2
    trap:
        csrr a1, mcause
        csrr a2, mepc
        j .
        "
    ));
    assert_eq!((x(&mcu, A1), x(&mcu, A2)), (1, BOOTRAM));
}

/// Section 4.3: "Boot RAM is hardwired to permit Secure access only", which
/// Machine mode has, so a stack works there.
#[test]
fn a_program_pushes_to_and_pops_from_the_boot_ram() {
    let mut mcu = run(asm!(
        "
        lui sp, 0x400e0
        addi sp, sp, 0x100
        li ra, 1
        li s0, 2
        li s1, 3
        cm.push {ra, s0-s1}, -16
        li ra, 0
        li s0, 0
        li s1, 0
        cm.pop {ra, s0-s1}, 16
        j .
        "
    ));
    assert_eq!((x(&mcu, RA), x(&mcu, S0), x(&mcu, S1)), (1, 2, 3));
    assert_eq!(x(&mcu, SP), BOOTRAM + 0x100);
    let words = [0xF4, 0xF8, 0xFC].map(|at| mcu.read(BOOTRAM + at, Size::Word).unwrap());
    assert_eq!(words, [1, 2, 3]);
}

/// Table 378 has cause 7 "if an AMO is attempted on a region that does not
/// support atomics", which the boot RAM is, as section 2.1.6 has the global
/// monitor for the SRAM only.
#[test]
fn an_amo_at_the_boot_ram_traps() {
    let mut mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x400e0
        li a1, 5
        sw a1, 0(a0)
        amoadd.w a2, a1, (a0)
        li a2, 9
        j .
        .p2align 2
    trap:
        csrr s0, mcause
        j .
        "
    ));
    assert_eq!((x(&mcu, S0), x(&mcu, A2)), (7, 0));
    assert_eq!(mcu.read(BOOTRAM, Size::Word), Ok(5));
}

/// Section 2.1.6: the global monitor lets atomic instructions work in the SRAM.
/// Table 378 has cause 7 "if an AMO is attempted on a region that does not
/// support atomics", which the ROM is.
#[test]
fn atomic_instructions_work_in_the_sram_only() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x20082
        addi a0, a0, -4
        li a1, 5
        sw a1, 0(a0)
        amoadd.w a1, a1, (a0)
        lw a2, 0(a0)
        amoadd.w a3, a1, (zero)
        j .
        .p2align 2
    trap:
        csrr s0, mcause
        j .
        "
    ));
    assert_eq!((x(&mcu, A1), x(&mcu, A2), x(&mcu, S0)), (5, 10, 7));
}

/// Table 95 has 52 interrupts, of which 46 to 51 have no source, and are only
/// ever pending because firmware forces them in MEIFA.
#[test]
fn the_core_has_52_interrupts() {
    let mcu = run(asm!(
        "
        # MEIFA, the window 3: interrupts 48 to 63.
        li a0, 0xffff0003
        csrw 0xbe2, a0
        csrrsi a1, 0xbe2, 3
        srli a1, a1, 16
        j .
        "
    ));
    assert_eq!(x(&mcu, A1), 0xF);
}

/// Rust's abort, and GCC's `__builtin_trap`, run an illegal instruction on
/// purpose. It is a finding, and with that allowed it only traps.
#[test]
fn an_illegal_instruction_is_a_finding() {
    let elf = asm!("la t0, trap\ncsrw mtvec, t0\nunimp\n.p2align 2\ntrap: csrr a0, mcause\nj .");
    let ComponentFault::Finding { kind, .. } = fault(with(elf).run(100)) else {
        panic!("no finding")
    };
    assert_eq!(kind, FindingKind::IllegalInstruction);
    let mut mcu = with(elf);
    mcu.sim.allow(FindingKind::IllegalInstruction);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(x(&mcu, A0), 2);
}

/// ACCESSCTRL has no model. After reset it lets U-mode reach the SRAM (section
/// 10.6.3), and what it does at the peripherals differs between them.
#[test]
fn a_program_in_u_mode_reaches_the_sram_and_no_peripheral() {
    let mut mcu = with(asm!(
        "
        # The PMP lets U-mode have everything.
        li a0, -1
        csrw pmpaddr0, a0
        li a0, 0x1f
        csrw pmpcfg0, a0
        la a0, user
        csrw mepc, a0
        li a0, 0x1800
        csrc mstatus, a0
        mret
    user:
        lui a0, 0x20001
        li a1, 7
        sw a1, 0(a0)
        lw a2, 0(a0)
        lui a0, 0x400e0
        lw a1, 0(a0)
        "
    ));
    let what = "an access to a peripheral in U-mode";
    assert_eq!(fault(mcu.run(100)), ComponentFault::Unmodelled { what });
    assert_eq!(x(&mcu, A2), 7);
}

/// Section 4.3: "Boot RAM is a 1 kB (256 × 32-bit) SRAM".
#[test]
fn the_boot_ram_holds_256_words() {
    let mut mcu = chip();
    for word in 0..256 {
        mcu.write(BOOTRAM + 4 * word, Size::Word, 0xA5A5_0000 | word).unwrap();
    }
    for word in 0..256 {
        assert_eq!(mcu.read(BOOTRAM + 4 * word, Size::Word), Ok(0xA5A5_0000 | word));
    }
    let expected = PeripheralFault::NoModel { register: None, offset: 0x400 };
    let stopped = in_peripheral(mcu.read(BOOTRAM + 0x400, Size::Word));
    assert_eq!(stopped, ("BOOTRAM".into(), expected));
}

/// Section 2.1.5: "the processor/DMA will pick out the correct byte lanes based
/// on transfer size and address LSBs".
#[test]
fn a_narrow_read_of_the_boot_ram_picks_its_bytes() {
    let mut mcu = chip();
    mcu.write(BOOTRAM + 8, Size::Word, 0x4433_2211).unwrap();
    assert_eq!(mcu.read(BOOTRAM + 9, Size::Byte), Ok(0x22));
    assert_eq!(mcu.read(BOOTRAM + 10, Size::Half), Ok(0x4433));
}

/// The boot ROM needs it, as it keeps structures of bytes in the boot RAM, and
/// sets bits of a halfword through an alias. The datasheet does not say what
/// such a write does.
#[test]
fn a_narrow_write_to_the_boot_ram_leaves_the_other_bytes() {
    let mut mcu = chip();
    mcu.write(BOOTRAM + 8, Size::Word, 0x4433_2211).unwrap();
    mcu.write(BOOTRAM + 9, Size::Byte, 0xAA).unwrap();
    assert_eq!(mcu.read(BOOTRAM + 8, Size::Word), Ok(0x4433_AA11));
    mcu.write(BOOTRAM + 10, Size::Half, 0xCCBB).unwrap();
    assert_eq!(mcu.read(BOOTRAM + 8, Size::Word), Ok(0xCCBB_AA11));
    mcu.write(BOOTRAM + SET + 10, Size::Half, 0x0044).unwrap();
    mcu.write(BOOTRAM + CLR + 8, Size::Byte, 0x01).unwrap();
    assert_eq!(mcu.read(BOOTRAM + 8, Size::Word), Ok(0xCCFF_AA10));
}

/// Section 4.3: "Boot RAM supports the standard atomic set/clear/XOR accesses",
/// which are those of section 2.1.3.
#[test]
fn the_boot_ram_has_atomic_access() {
    let mut mcu = chip();
    let addr = BOOTRAM + 0x3FC;
    mcu.write(addr, Size::Word, 0b1100).unwrap();
    mcu.write(addr + XOR, Size::Word, 0b1010).unwrap();
    assert_eq!(mcu.read(addr, Size::Word), Ok(0b0110));
    mcu.write(addr + SET, Size::Word, 0b1010).unwrap();
    assert_eq!(mcu.read(addr, Size::Word), Ok(0b1110));
    mcu.write(addr + CLR, Size::Word, 0b1010).unwrap();
    assert_eq!(mcu.read(addr, Size::Word), Ok(0b0100));
}

/// The datasheet does not say what a read at an alias for atomic access gives.
/// From 0x4000 on, narrow writes are not replicated (section 2.1.5).
#[test]
fn a_read_at_an_alias_of_the_boot_ram_stops_the_run() {
    let atomic = "a read at an alias for atomic access";
    let plain = "an access without replicated data, at 0x4000 and up";
    for (offset, what) in [(XOR, atomic), (CLR, atomic), (0x4000, plain), (0x7000, plain)] {
        let stopped = unmodelled(chip().read(BOOTRAM + offset, Size::Word));
        assert_eq!(stopped, ("BOOTRAM".into(), what), "{offset:#x}");
    }
    let stopped = unmodelled(chip().write(BOOTRAM + 0x4000, Size::Word, 0));
    assert_eq!(stopped, ("BOOTRAM".into(), plain));
}

/// Table 446: "This registers always ORs writes into its current contents."
#[test]
fn a_write_once_bit_stays_set() {
    let mut mcu = chip();
    for register in [WRITE_ONCE0, WRITE_ONCE1] {
        assert_eq!(mcu.read(register, Size::Word), Ok(0));
        mcu.write(register, Size::Word, 0b0101).unwrap();
        mcu.write(register, Size::Word, 0b0010).unwrap();
        assert_eq!(mcu.read(register, Size::Word), Ok(0b0111));
        mcu.write(register + CLR, Size::Word, 0b0111).unwrap();
        mcu.write(register + XOR, Size::Word, 0b1001).unwrap();
        assert_eq!(mcu.read(register, Size::Word), Ok(0b1111));
        // Section 2.1.5: a narrow write goes to every byte of the register.
        mcu.write(register, Size::Byte, 0x80).unwrap();
        assert_eq!(mcu.read(register, Size::Word), Ok(0x8080_808F));
    }
}

/// Table 448: "Read to claim and check. Write to unclaim. The value returned on
/// successful claim is 1 << n, and on failed claim is zero." Table 447 has a
/// set bit for each lock that is unclaimed.
#[test]
fn a_read_claims_a_boot_lock_and_a_write_unclaims_it() {
    let mut mcu = chip();
    assert_eq!(mcu.read(BOOTLOCK_STAT, Size::Word), Ok(0xFF));
    for lock in 0..8 {
        let (register, bit) = (BOOTLOCK0 + 4 * lock, 1 << lock);
        assert_eq!(mcu.read(register, Size::Word), Ok(bit));
        assert_eq!(mcu.read(register, Size::Word), Ok(0));
        assert_eq!(mcu.read(BOOTLOCK_STAT, Size::Word), Ok(0xFF & !bit));
        mcu.write(register, Size::Word, 0).unwrap();
        assert_eq!(mcu.read(BOOTLOCK_STAT, Size::Word), Ok(0xFF));
    }
}

/// The datasheet does not say what either does.
#[test]
fn an_atomic_access_to_a_boot_lock_and_a_write_of_their_status_stop_the_run() {
    let stopped = unmodelled(chip().write(BOOTLOCK0 + SET, Size::Word, 1));
    assert_eq!(stopped, ("BOOTRAM".into(), "an atomic access to a boot lock"));
    let stopped = unmodelled(chip().write(BOOTLOCK_STAT, Size::Word, 1));
    assert_eq!(stopped, ("BOOTRAM".into(), "a write to BOOTLOCK_STAT"));
}

/// Section 4.3.1: a write-once bit "can only be cleared by a system reset", and
/// section 4.3: the boot RAM "is always powered when the switched core domain
/// is powered".
#[test]
fn a_reset_clears_the_boot_registers_and_keeps_the_boot_ram() {
    let mut mcu = chip();
    for (addr, value) in [(BOOTRAM, 0x1234), (SRAM, 0x5678), (WRITE_ONCE0, 1)] {
        mcu.write(addr, Size::Word, value).unwrap();
    }
    mcu.read(BOOTLOCK0, Size::Word).unwrap();
    mcu.reset(Reset::External).unwrap();
    let after = [BOOTRAM, SRAM, WRITE_ONCE0, BOOTLOCK_STAT];
    let after = after.map(|addr| mcu.read(addr, Size::Word).unwrap());
    assert_eq!(after, [0x1234, 0x5678, 0, 0xFF]);
}

/// Why the chip that `config` describes does not build.
pub(crate) fn refused(config: Config) -> String {
    match Standalone::new(config) {
        Err(BuildError::Config { why, .. }) => why,
        Err(other) => panic!("another error: {other}"),
        Ok(_) => panic!("it builds"),
    }
}

/// Section 4.1: "A 32 kB read-only memory (ROM)".
#[test]
fn a_boot_rom_of_another_size_is_refused() {
    let small = Config::new(device(), &[0; 0x4000]).part("RP2350B");
    assert_eq!(refused(small), "the boot ROM's image has 16384 bytes, and the ROM 32768");
}

#[test]
fn a_chip_needs_one_of_its_parts() {
    let none = refused(Config::new(device(), &rom()));
    assert_eq!(none, "give its part with Config::part, one of RP2350A, RP2350B");
    let other = refused(Config::new(device(), &rom()).part("RP2040"));
    assert_eq!(other, "it has no part RP2040");
}

/// Section 6.3: the regulator "will power up as soon as its supplies are
/// available", with "a nominal 1.1 V output". Table 1679: DVDD is on pins 6, 23
/// and 39 of the QFN-60, and VREG_LX on 48.
#[test]
fn the_regulator_supplies_the_core_with_1_1_volts() {
    let mut mcu = with(asm!("j ."));
    let [dvdd, lx] = ["6", "48"].map(|pin| mcu.supply(pin).unwrap());
    assert_eq!(dvdd, lx);
    mcu.advance_to(Time::from_us(10)).unwrap();
    let volts = mcu.sim.voltage(dvdd, mcu.rails.gnd).unwrap();
    assert!((volts - 1.1).abs() < 0.001, "{volts}");
}

/// Section 6.3.7: the digital core can be on "an external 1.1 V supply", with
/// VREG_LX open.
#[test]
fn the_core_runs_on_an_external_supply() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("3V3", "GND", 3.3);
    let core = sim.net_add("1V1");
    sim.source_add(core, rails.gnd, 1.1);
    let chip = Mcu::builder("U1", config()).rails(rails);
    let id = chip.supply("6", core).supply("23", core).supply("39", core).build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(asm!("j ."), EM_RISCV).unwrap()).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
}
