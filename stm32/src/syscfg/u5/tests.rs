//! Tests of SYSCFG on the STM32U545, on the whole chip: RM0456 rev 7 chapter
//! 15.

use microsim_arm::fp_flags::{DZC, IDC, IOC, IXC, OFC, UFC};
use microsim_asm::thumb_asm;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_core::{Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::adc::u5::tests::what;
use crate::rcc::u5::tests::{chip, of, refusal_of};
use crate::stm32u545::Standalone;
use crate::{Config, Param};

const SYSCFG: u32 = 0x4600_0400;
/// Section 11.8.36: SYSCFGEN is bit 1.
const APB3ENR: u32 = 0x4602_0CA8;
const APB3RSTR: u32 = 0x4602_0C80;

/// The chip with SYSCFG clocked.
fn with_syscfg() -> Standalone {
    let mut mcu = chip();
    mcu.write(APB3ENR, Size::Word, 1 << 1).unwrap();
    mcu
}

fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(SYSCFG + offset, Size::Word).unwrap()
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(SYSCFG + offset, Size::Word, value)
}

/// SYSCFG refusing something it does not model.
fn refusal<T>(what: &'static str) -> Result<T, Fault> {
    refusal_of("SYSCFG", what)
}

/// The reset values of section 15.3.
#[test]
fn the_registers_start_at_their_reset_values() {
    let mut mcu = with_syscfg();
    for (offset, value) in [
        (SECCFGR, 0),
        (CFGR1, 0),
        (FPUIMR, 0x1F),
        (CNSLCKR, 0),
        (CSLCKR, 0),
        (CFGR2, 0),
        (CCCSR, 0xA),
        (CCVR, 0),
        (CCCR, 0x7878),
        (RSSCMDR, 0),
    ] {
        assert_eq!(read(&mut mcu, offset), value, "{offset:#X}");
    }
}

/// Section 15.2.2, table 131, and sections 15.3.1, 15.3.5 and 15.3.11: "When
/// the system is not secure (TZEN = 0), this register is RAZ/WI."
#[test]
fn the_registers_of_secure_code_read_0_and_ignore_writes() {
    let mut mcu = with_syscfg();
    for offset in [SECCFGR, CSLCKR, RSSCMDR] {
        write(&mut mcu, offset, 1).unwrap();
        assert_eq!(read(&mut mcu, offset), 0, "{offset:#X}");
    }
}

/// Sections 15.3.2, 15.3.3, 15.3.8 and 15.3.10. RDY1 and RDY2 of SYSCFG_CCCSR
/// are read-only.
#[test]
fn the_registers_keep_what_is_written() {
    let mut mcu = with_syscfg();
    for (offset, value, reads) in [
        (CFGR1, 0x000F_0000, 0x000F_0000),
        (FPUIMR, 0x3F, 0x3F),
        (CCCSR, 0x302, 0x002),
        (CCCR, 0x1234, 0x1234),
    ] {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), reads, "{offset:#X}");
    }
}

/// Section 15.3.6: each lock bit "is set by software and cleared only by a
/// system reset".
#[test]
fn the_locks_of_cfgr2_are_set_only_until_a_reset() {
    let mut mcu = with_syscfg();
    write(&mut mcu, CFGR2, 0b0001).unwrap();
    write(&mut mcu, CFGR2, 0b1110).unwrap();
    write(&mut mcu, CFGR2, 0).unwrap();
    assert_eq!(read(&mut mcu, CFGR2), 0b1111);
    mcu.reset(Reset::External).unwrap();
    mcu.write(APB3ENR, Size::Word, 1 << 1).unwrap();
    assert_eq!(read(&mut mcu, CFGR2), 0);
}

/// Section 15.3.2: BOOSTEN and ANASWVDD select the supply of the analog
/// switches, for the models of the analog peripherals.
#[test]
fn the_supply_of_the_analog_switches_is_a_signal() {
    let mut mcu = with_syscfg();
    let level = |mcu: &Standalone, name: &str| mcu.nets().level(mcu.nets().find(name).unwrap());
    for value in [0, 1 << 8, 1 << 9, 0b11 << 8, 0] {
        write(&mut mcu, CFGR1, value).unwrap();
        assert_eq!(read(&mut mcu, CFGR1), value);
        let high = [BOOSTEN, ANASWVDD].map(|name| level(&mcu, name) == Level::High);
        assert_eq!(high, [value & 1 << 8 != 0, value & 1 << 9 != 0]);
    }
}

#[test]
fn what_syscfg_does_not_model_is_refused() {
    let cells = "an I/O compensation cell (SYSCFG_CCCSR EN1, EN2, EN3)";
    let core = "locking the MPU or VTOR (SYSCFG_CNSLCKR)";
    let mut mcu = with_syscfg();
    for (offset, value, what) in [
        (CFGR1, 1 << 10, "setting a reserved bit of SYSCFG_CFGR1"),
        // SRAMCACHED, for the larger chips' DCACHE2.
        (CFGR1, 1 << 28, "setting a reserved bit of SYSCFG_CFGR1"),
        (FPUIMR, 1 << 6, "setting a reserved bit of SYSCFG_FPUIMR"),
        (CNSLCKR, 1 << 0, core),
        (CNSLCKR, 1 << 1, core),
        (CNSLCKR, 1 << 2, "setting a reserved bit of SYSCFG_CNSLCKR"),
        (CFGR2, 1 << 4, "setting a reserved bit of SYSCFG_CFGR2"),
        (MESR, 1, ERASE_STATUS),
        (CCCSR, 1 << 0, cells),
        (CCCSR, 1 << 2, cells),
        (CCCSR, 1 << 5, "setting a reserved bit of SYSCFG_CCCSR"),
        (CCCR, 1 << 16, "setting a reserved bit of SYSCFG_CCCR"),
    ] {
        assert_eq!(write(&mut mcu, offset, value), refusal(what));
    }
    assert_eq!(mcu.read(SYSCFG + MESR, Size::Word), refusal(ERASE_STATUS));
    let narrow = "an access to SYSCFG narrower than a word";
    assert_eq!(mcu.read(SYSCFG + CFGR1, Size::Half), refusal(narrow));
}

#[test]
fn syscfg_needs_its_clock() {
    let mut mcu = chip();
    let off = "SYSCFG with its clock disabled in RCC_APB3ENR";
    assert_eq!(mcu.read(SYSCFG + CFGR1, Size::Word), refusal(off));
}

/// Section 15.3.3: FPU_IE[0] to FPU_IE[5] enable the interrupts of the invalid
/// operation, divide-by-zero, underflow, overflow, input denormal and inexact
/// flags. The inexact one is "disable at reset".
#[test]
fn fpuimr_enables_each_of_fpscr_s_flags_onto_the_fpu_interrupt() {
    let flags = [IOC, DZC, UFC, OFC, IDC, IXC];
    for (bit, flag) in flags.into_iter().enumerate() {
        assert!(fpu_requests(1 << bit, flag), "FPU_IE[{bit}]");
        assert!(!fpu_requests(1 << bit, fp_flags::FLAGS & !flag), "FPU_IE[{bit}]");
        assert_eq!(fpu_requests(FPUIMR_RESET, flag), flag != IXC);
    }
}

/// Writes r4 to SYSCFG_FPUIMR, enables the FPU and IRQ 95, the FPU's, and
/// divides by zero. The handler counts its entries in r5, and at the third
/// clears the flags in the FPSCR it stacked: a read of FPSCR, into r6, saves
/// the floating-point state, and FPSCR is at FPCAR + 0x40.
fn dividing_by_zero(fpuimr: u32) -> Standalone {
    let mut mcu = with_syscfg();
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .fpu fpv5-sp-d16
            .word 0x20001000, main
            .org 4 * 111
            .word fpu
            .thumb_func
        main:
            ldr r0, =0x46020CA8
            movs r1, #2
            str r1, [r0]
            ldr r0, =0x46000400
            str r4, [r0, #8]
            ldr r0, =0xE000ED88
            mov r1, #0xF00000
            str r1, [r0]
            ldr r0, =0xE000E108
            mov r1, #1 << 31
            str r1, [r0]
            dsb
            isb
            vmov.f32 s0, #1.0
            vdiv.f32 s2, s0, s1
            b .
            .thumb_func
        fpu:
            adds r5, #1
            cmp r5, #3
            bne 1f
            vmrs r6, fpscr
            ldr r1, =0xE000EF38
            ldr r1, [r1]
            ldr r0, [r1, #0x40]
            bic r0, r0, #0x8F
            str r0, [r1, #0x40]
            dmb
        1:
            bx lr
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[4] = fpuimr;
    mcu.run_until(Time::from_us(1000)).unwrap();
    mcu
}

/// Table 186: the FPU interrupt is vector 95. It lasts while the flag is set,
/// so the handler runs again until it clears the flag in the stacked FPSCR.
#[test]
fn a_division_by_zero_requests_the_fpu_interrupt_until_its_flag_is_cleared() {
    let mcu = dividing_by_zero(FPUIMR_RESET);
    assert_eq!((mcu.cpu.r[5], mcu.cpu.r[6]), (3, 0));
    assert_eq!(mcu.cpu.fpscr & fp_flags::FLAGS, 0);
}

/// Section 15.3.3: FPU_IE[1] enables the divide-by-zero interrupt.
#[test]
fn a_division_by_zero_requests_nothing_without_its_bit_of_fpuimr() {
    let mcu = dividing_by_zero(FPUIMR_RESET & !(1 << 1));
    assert_eq!(mcu.cpu.r[5], 0);
    assert_eq!(mcu.cpu.fpscr & fp_flags::FLAGS, DZC);
}

/// A system reset clears FPSCR, and the request with it.
#[test]
fn a_reset_withdraws_the_fpu_interrupt() {
    let mut mcu = dividing_by_zero(FPUIMR_RESET & !(1 << 1));
    mcu.reset(Reset::External).unwrap();
    mcu.write(APB3ENR, Size::Word, 1 << 1).unwrap();
    assert_eq!(read(&mut mcu, FPUIMR), FPUIMR_RESET);
    assert_eq!(*mcu.chip.io.interrupts(mcu.cycles()), Lines::default());
}

/// RM0456 rev 7 section 11.8.28: SYSCFGRST in RCC_APB3RSTR. Embassy resets
/// SYSCFG so as it starts. FPSCR's flags, and with them the request, are the
/// core's.
#[test]
fn a_reset_of_syscfg_alone_puts_back_its_registers() {
    let mut mcu = dividing_by_zero(FPUIMR_RESET & !(1 << 1));
    for (offset, value) in [(CFGR1, 0b11 << 8), (CCCSR, 0), (CCCR, 0)] {
        write(&mut mcu, offset, value).unwrap();
    }
    let nets = mcu.nets();
    let boosten = nets.find(BOOSTEN).unwrap();
    assert_eq!(nets.level(boosten), Level::High);
    for value in [1 << 1, 0] {
        mcu.write(APB3RSTR, Size::Word, value).unwrap();
    }
    assert_eq!([CFGR1, FPUIMR, CCCSR, CCCR].map(|at| read(&mut mcu, at)), [0, 0x1F, 0xA, 0x7878]);
    assert_eq!(mcu.nets().level(boosten), Level::Low);
    assert_eq!(*mcu.chip.io.interrupts(mcu.cycles()), Lines::line(95));
    write(&mut mcu, CFGR2, 1).unwrap();
    let what = "a reset of SYSCFG alone with a lock of SYSCFG_CFGR2 set";
    mcu.write(APB3RSTR, Size::Word, 1 << 1).unwrap();
    let soon = mcu.sim.now() + Time::from_us(1);
    assert_eq!(mcu.advance_to(soon), refusal(what));
}

/// The STM32U595 with SYSCFG clocked.
fn u595() -> Standalone {
    let config = Config::new(crate::stm32u595::device()).params(Param::Typical).skip_start_up();
    let mut mcu = of(config);
    mcu.write(APB3ENR, Size::Word, 1 << 1).unwrap();
    mcu
}

/// Sections 15.3.12 and 15.3.13: PDCTRL is bit 1, and the fields of
/// SYSCFG_OTGHSPHYTUNER2 are among bits that are not all 0.
#[test]
fn the_registers_of_the_phy_keep_what_is_written_until_a_reset() {
    let mut mcu = u595();
    let read_both = |mcu: &mut Standalone| [OTGHSPHYCR, OTGHSPHYTUNER2].map(|at| read(mcu, at));
    assert_eq!(read_both(&mut mcu), [0, TUNER2_RESET]);
    let tune = TUNER2_RESET & !(SQRXTUNE | COMPDISTUNE) | 0b10 << 13 | 0b010;
    write(&mut mcu, OTGHSPHYTUNER2, tune).unwrap();
    write(&mut mcu, OTGHSPHYCR, 0b0011 << 2 | PDCTRL).unwrap();
    write(&mut mcu, OTGHSPHYCR, 0b0011 << 2 | PDCTRL | PHY_EN).unwrap();
    assert_eq!(read_both(&mut mcu), [0b0011 << 2 | PDCTRL | PHY_EN, tune]);
    mcu.write(APB3RSTR, Size::Word, 1 << 1).unwrap();
    mcu.write(APB3RSTR, Size::Word, 0).unwrap();
    assert_eq!(read_both(&mut mcu), [0, TUNER2_RESET]);
}

/// Section 15.3.12: the values of CLKSEL, of which the others are reserved.
#[test]
fn clksel_has_six_frequencies() {
    let hz = |clksel: u32| phy_clock_hz(clksel << 2);
    for (clksel, khz) in [
        (0b0011, 16_000),
        (0b1000, 19_200),
        (0b1001, 20_000),
        (0b1010, 24_000),
        (0b1110, 26_000),
        (0b1011, 32_000),
    ] {
        assert_eq!(hz(clksel), Some(khz * 1000), "{clksel:#b}");
    }
    assert_eq!((0..16).filter(|&clksel| hz(clksel).is_some()).count(), 6);
}

/// Section 15.2.3 has CLKSEL set before EN.
#[test]
fn a_wrong_use_of_the_registers_of_the_phy_is_refused() {
    let why = |offset, value| {
        let mut mcu = u595();
        write(&mut mcu, OTGHSPHYCR, 0b0011 << 2 | PHY_EN).unwrap();
        what(write(&mut mcu, offset, value).unwrap_err())
    };
    for (offset, value, expected) in [
        (OTGHSPHYCR, 1 << 6, "setting a reserved bit"),
        (OTGHSPHYCR, 0b1011 << 2 | PHY_EN, "CLKSEL with EN set"),
        (OTGHSPHYTUNER2, 0, "a change of a reserved bit"),
        (OTGHSPHYTUNER2, TUNER2_RESET | COMPDISTUNE, "a reserved value of a field"),
    ] {
        let why = why(offset, value);
        assert!(why.contains(expected), "{offset:#x} {value:#x}: {why}");
    }
    let error = write(&mut u595(), OTGHSPHYCR, PHY_EN).unwrap_err();
    assert!(what(error).contains("reserved CLKSEL"));
    // A chip without the OTG_HS has neither.
    for offset in [OTGHSPHYCR, OTGHSPHYTUNER2] {
        assert!(with_syscfg().read(SYSCFG + offset, Size::Word).is_err(), "{offset:#x}");
    }
}
