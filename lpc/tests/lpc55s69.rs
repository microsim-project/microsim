//! The LPC55S69 running small programs, against the user manual, UM11126 rev
//! 2.8.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_lpc::lpc55s69::{Config, Standalone, Stop, device};

use crate::bench::config;

/// A chip of `config` after it ran `program` for 100 µs.
fn run_on(config: Config, program: &[u8]) -> (Standalone, Result<Stop, Fault>) {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    let stop = mcu.advance_to(Time::from_us(100));
    (mcu, stop)
}

fn run(program: &[u8]) -> (Standalone, Result<Stop, Fault>) {
    run_on(config(), program)
}

fn word(mcu: &Standalone, addr: u32) -> u32 {
    mcu.mem.peek(addr, Size::Word).unwrap()
}

/// What stops a chip that starts with these words at 0x00, 0x04 and 0x24, and
/// "b ." everywhere else.
fn fault_of([stack, start, kind]: [u32; 3]) -> String {
    let mut words = [0xE7FE_E7FE_u32; 0x20];
    (words[0], words[1], words[9]) = (stack, start, kind);
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&[Segment { addr: 0, data }]).unwrap();
    mcu.advance_to(Time::from_us(100)).unwrap_err().to_string()
}

/// Table 177: the image starts with its stack pointer and the first
/// instruction. Table 4: SRAM 0 to 4 and SRAM X. Section 7.5.3.1: a TrustZone
/// enabled image starts in Secure state, which can read the SAU's registers.
#[test]
fn a_program_runs_from_flash_in_secure_state() {
    let (mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x40000220
            mov r1, #0x40
            str r1, [r0]
            ldr r0, =0x20000000
            movw r1, #0x1234
            str r1, [r0]
            ldr r0, =0x20043FFC
            str r1, [r0]
            ldr r0, =0x04007FFC
            str r1, [r0]
            ldr r0, =0xE000EDD4
            ldr r1, [r0]
            ldr r0, =0x20000004
            str r1, [r0]
            b .
        "
    ));
    assert_eq!(stop, Ok(Stop::Deadline));
    assert_eq!(word(&mcu, 0x2000_0000), 0x1234);
    assert_eq!(word(&mcu, 0x2004_3FFC), 0x1234);
    assert_eq!(word(&mcu, 0x0400_7FFC), 0x1234);
    // SAU_TYPE.SREGION.
    assert_eq!(word(&mcu, 0x2000_0004), 8);
}

/// Section 2.1.3: "Address bit 28 is not decoded in memory access hardware, so
/// each physical location appears in two places". This image is linked at the
/// Secure addresses, as a Secure one is.
#[test]
fn memory_is_at_its_secure_address_too() {
    let (mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x10000000",
        "
            .word 0x30010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x30000000
            movw r1, #0x1234
            str r1, [r0]
            ldr r0, =0x20000000
            ldr r1, [r0]
            str r1, [r0, #4]
            ldr r0, =0x14000000
            str r1, [r0]
            ldr r0, =0x50000228
            mov r2, #0x40
            str r2, [r0]
            ldr r0, =0x50100000
            str r1, [r0]
            b .
        "
    ));
    assert_eq!(stop, Ok(Stop::Deadline));
    for addr in [0x2000_0000, 0x2000_0004, 0x0400_0000, 0x4010_0000] {
        assert_eq!(word(&mcu, addr), 0x1234, "{addr:#x}");
    }
}

/// Section 7.5.3.1.1: for a TrustZone disabled image the ROM "switches from
/// secure to normal world and finally jumps to user application". The SAU's
/// registers read as zero there.
#[test]
fn a_trustzone_disabled_image_runs_in_non_secure_state() {
    let program = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x1C, 1, 0
            .word 0x4000
            .fill 0x18, 1, 0
            .thumb_func
        main:
            ldr r0, =0xE000EDD4
            ldr r1, [r0]
            ldr r0, =0x20000000
            str r1, [r0]
            movw r1, #0x1234
            str r1, [r0, #4]
            ldr r0, =0x30000000
            str r1, [r0]
            b .
        "
    );
    let (mcu, stop) = run_on(config().trust_zone(false), program);
    assert_eq!(word(&mcu, 0x2000_0000), 0);
    assert_eq!(word(&mcu, 0x2000_0004), 0x1234);
    let fault = stop.unwrap_err().to_string();
    assert!(fault.contains("a Non-secure access to a Secure address"), "{fault}");
    // A chip that starts in Secure state does not start it.
    let fault = run(program).1.unwrap_err().to_string();
    assert!(fault.contains("TrustZone disabled image"), "{fault}");
}

/// Table 5 has SYSCON at 0x4000_0000 and, in Secure state, at 0x5000_0000.
/// Table 38 has FMCFLUSH at offset 0x41C.
#[test]
fn a_register_without_a_model_is_a_fault_that_names_it() {
    let (_, stop) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x5000041C
            mov r1, #1
            str r1, [r0]
            b .
        "
    ));
    let fault = stop.unwrap_err().to_string();
    assert!(fault.contains("SYSCON: FMCFLUSH is not modelled yet"), "{fault}");
}

/// Tables 5 and 6, and those of the peripherals' registers.
#[test]
fn every_peripheral_names_its_registers_at_both_addresses() {
    let mut mcu = Standalone::new(config()).unwrap();
    for (addr, bits) in [(0x4000_0224, 1 << 2), (0x4000_0228, 1 << 24)] {
        mcu.write(addr, Size::Word, bits).unwrap();
    }
    let mut fault_at = |addr, size| mcu.read(addr, size).unwrap_err().to_string();
    for (addr, name) in [(0x4008_5000, "SCT0: CONFIG"), (0x400A_5000, "CASPER: CTRL0")] {
        for addr in [addr, addr | 1 << 28] {
            let fault = fault_at(addr, Size::Word);
            assert!(fault.contains(&format!("{name} is not modelled yet")), "{addr:#x}: {fault}");
        }
    }
    let fault = fault_at(0x4000_0004, Size::Word);
    assert!(fault.contains("SYSCON: offset 0x4, where it has no register"), "{fault}");
}

/// Table 4: the boot ROM, and the flash from its last 10 kB on.
#[test]
fn the_boot_rom_and_the_end_of_the_flash_are_faults() {
    let mut mcu = Standalone::new(config()).unwrap();
    for (addr, what) in [
        (0x0300_0000, "the boot ROM"),
        (0x1301_FFFC, "the boot ROM"),
        (0x0009_D800, "the protected flash region"),
        (0x0009_FCD4, "the protected flash region"),
        (0x1009_FFFC, "the protected flash region"),
    ] {
        let fault = mcu.read(addr, Size::Word).unwrap_err().to_string();
        assert!(fault.contains(what), "{addr:#x}: {fault}");
    }
    mcu.load(&[Segment { addr: 0x0009_D7FC, data: vec![1, 2, 3, 4] }]).unwrap();
    assert_eq!(mcu.read(0x0009_D7FC, Size::Word), Ok(0x0403_0201));
}

/// `fsl_power.c` of NXP's SDK, as the manual has the area as "Reserved for NXP
/// internal use only": bit 0 of a trim says that it is valid.
#[test]
fn the_voltage_trims_are_those_of_a_chip_without_any() {
    let mut mcu = Standalone::new(config()).unwrap();
    for addr in (0x9_FCD8..0x9_FCF0).step_by(4).chain([0x9_FD30, 0x9_FD40, 0x1009_FCD8]) {
        assert_eq!(mcu.read(addr, Size::Word), Ok(0), "{addr:#x}");
    }
    assert!(mcu.read(0x9_FCD8, Size::Byte).is_err());
    assert!(mcu.write(0x9_FCD8, Size::Word, 0).is_err());
}

/// Table 188, and ES_LPC55S6x rev 2.9 section 5.2, erratum ROM.7.
#[test]
fn an_image_that_the_boot_rom_does_not_start_is_a_fault() {
    for (header, what) in [
        ([0x2000_1000, 0x41, 4], "starting a signed image"),
        ([0x2000_1000, 0x41, 0x2000], "a plain image that presets TrustZone"),
        ([0x2000_1000, 0x41, 1], "a reserved image type"),
        ([0x2004_0000, 0x41, 0], "erratum ROM.7"),
        ([0xFFFF_FFFF; 3], "the flash has no image"),
    ] {
        let fault = fault_of(header);
        assert!(fault.contains("BOOT") && fault.contains(what), "{fault}");
    }
}

/// A reset by SYSRESETREQ starts the image again. The RAM, which it leaves as
/// it is, counts them here. Section 13.4.13: SYSTEMRESET of AOREG1, "a System
/// Reset requested by the ARM CPU".
#[test]
fn a_software_reset_starts_the_program_again() {
    let (mut mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x20000000
            ldr r1, [r0]
            add r1, #1
            str r1, [r0]
            cmp r1, #3
            beq done
            ldr r0, =0xE000ED0C
            ldr r1, =0x05FA0004
            str r1, [r0]
        done:
            b .
        "
    ));
    assert_eq!(stop, Ok(Stop::Deadline));
    assert_eq!(word(&mcu, 0x2000_0000), 3);
    assert_eq!(mcu.read(0x4002_0084, Size::Word).unwrap(), 1 << 7);
}

/// Section 50.2: both CPUs have the DWT, with four comparators and trace, which
/// DWT_CTRL says. DDI 0553B.z section D1.2.59: CYCCNT counts the clock. Eight
/// more NOPs take 8 more cycles.
#[test]
fn a_program_counts_its_cycles_with_the_dwt() {
    let (mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0xE000EDFC
            mov r1, #1 << 24
            str r1, [r0]
            ldr r0, =0xE0001000
            ldr r4, [r0]
            add r1, r4, #1
            str r1, [r0]
            .balign 16
            ldr r1, [r0, #4]
            .rept 2
            nop
            .endr
            ldr r2, [r0, #4]
            .rept 10
            nop
            .endr
            ldr r3, [r0, #4]
            subs r3, r2
            subs r2, r1
            subs r3, r2
            ldr r0, =0x20000000
            strd r4, r3, [r0]
            b .
        "
    ));
    assert_eq!(stop, Ok(Stop::Deadline));
    assert_eq!((word(&mcu, 0x2000_0000), word(&mcu, 0x2000_0004)), (0x4000_0000, 8));
}

/// Section 4.5 gives MAINCLKSELA's reset value, FRO 12 MHz, as the one that a
/// program finds. Section 6.4.1 has the boot ROM choose 48 or 96 MHz. No
/// measurement on hardware settles it yet.
#[test]
fn the_core_runs_at_12_mhz() {
    let (mcu, _) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            b .
        "
    ));
    assert_eq!(mcu.time_of_cycle(12_000_000), Time::from_us(1_000_000));
}

#[test]
fn a_chip_needs_one_of_its_parts() {
    let why = |config: Config| match Standalone::new(config) {
        Err(BuildError::Config { why, .. }) => why,
        _ => panic!("it was built"),
    };
    assert!(why(Config::new(device())).contains("give its part with Config::part"));
    assert_eq!(why(Config::new(device()).part("LPC55S69")), "it has no part LPC55S69");
    for part in ["LPC55S69JBD100", "LPC55S69JBD64", "LPC55S69JEV98", "LPC55S69JEV59"] {
        assert!(Standalone::new(Config::new(device()).part(part)).is_ok(), "{part}");
    }
}

/// Every bit of AHBCLKCTRL0 to 2 and PRESETCTRL0 to 2 that is a peripheral's,
/// with a register of it.
const CLOCKED: [(u32, u32, u32, &str); 36] = [
    (0, 11, 0x4000_6000, "INPUTMUX"),
    (0, 13, 0x4000_1000, "IOCON"),
    (0, 18, 0x4000_4000, "PINT"),
    (0, 19, 0x4000_2000, "GINT0"),
    (0, 19, 0x4000_3000, "GINT1"),
    (0, 20, 0x4008_2000, "DMA0"),
    (0, 21, 0x4009_5000, "CRC_ENGINE"),
    (0, 22, 0x4000_C000, "WWDT"),
    (0, 23, 0x4002_C000, "RTC"),
    (0, 26, 0x4008_B000, "MAILBOX"),
    (0, 27, 0x400A_0000, "ADC0"),
    (1, 0, 0x4000_D000, "MRT0"),
    (1, 1, 0x4002_D000, "OSTIMER"),
    (1, 2, 0x4008_5000, "SCT0"),
    (1, 10, 0x4000_E000, "UTICK0"),
    (1, 11, 0x4008_6FF8, "FLEXCOMM0"),
    (1, 18, 0x4009_8FF8, "FLEXCOMM7"),
    (1, 22, 0x4002_8000, "CTIMER2"),
    (1, 25, 0x4008_4000, "USB0"),
    (1, 26, 0x4000_8000, "CTIMER0"),
    (1, 27, 0x4000_9000, "CTIMER1"),
    (2, 1, 0x400A_7000, "DMA1"),
    (2, 3, 0x4009_B000, "SDIF"),
    (2, 4, 0x400A_3000, "USBHSH"),
    (2, 5, 0x4009_4000, "USBHSD"),
    (2, 13, 0x4003_A000, "RNG"),
    (2, 15, 0x4002_3000, "SYSCTL"),
    (2, 17, 0x400A_2000, "USBFSH"),
    (2, 18, 0x400A_4000, "HASHCRYPT"),
    (2, 19, 0x400A_6000, "POWERQUAD"),
    (2, 20, 0x4003_D000, "PLU"),
    (2, 21, 0x4002_9000, "CTIMER3"),
    (2, 22, 0x4002_A000, "CTIMER4"),
    (2, 27, 0x4001_3000, "ANACTRL"),
    (2, 28, 0x4009_FFF8, "FLEXCOMM8"),
    (2, 29, 0x400A_8000, "SECGPIO"),
];

/// Tables 55 to 57, and 45 to 47. The manual does not say what an access to a
/// peripheral does whose clock is off or that is held in reset.
#[test]
fn a_peripheral_without_its_clock_or_in_reset_is_a_fault_that_names_it() {
    for (register, bit, addr, name) in CLOCKED {
        let mut mcu = Standalone::new(config()).unwrap();
        let mut set = |offset: u32, bits: u32| {
            mcu.write(0x4000_0000 + offset + 4 * register, Size::Word, bits).unwrap();
            mcu.read(addr, Size::Word).err().map(|fault| fault.to_string()).unwrap_or_default()
        };
        let off = format!("while its clock is off (AHBCLKCTRL{register})");
        let others = [0x0CFF_E9FA, 0x0E47_FC07, 0x79FF_A1FE][register as usize] & !(1 << bit);
        set(0x240, 1 << bit);
        let fault = set(0x220, others);
        assert!(fault.contains(name) && fault.contains(&off), "{fault}");
        let fault = set(0x220, 1 << bit);
        assert!(!fault.contains(&off), "{name}: {fault}");
        let fault = set(0x120, 1 << bit);
        assert!(fault.contains(name) && fault.contains("held in reset"), "{fault}");
        let fault = set(0x140, 1 << bit);
        assert!(!fault.contains("held in reset"), "{name}: {fault}");
        let fault = set(0x240, 1 << bit);
        assert!(fault.contains(&off), "{name}: {fault}");
    }
}

/// Tables 55 and 57: the clocks of SRAM 1 to 4 and of the USB's RAM are off
/// after reset. Table 4 has the RAMs. SRAM 0 and SRAM X have no clock enable.
///
/// The boot ROM leaves those of SRAM 1 to 4 on, of which the manual says
/// nothing. The start-up code of NXP's SDK has its stack in SRAM 3 and pushes
/// to it before it turns that clock on, and the firmware of the Solo 2 has its
/// data in SRAM 1 and 2 and its stack in SRAM 2 to 4 and turns none of them on.
#[test]
fn a_ram_is_a_fault_while_its_clock_is_off() {
    let program = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x20000000
            ldr r1, [r0]
            ldr r2, [r0, #4]
            ldr r3, [r0, #8]
            str r2, [r1]
            movs r4, #1
            str r4, [r0, #12]
            str r2, [r3]
            movs r4, #2
            str r4, [r0, #12]
            b .
        "
    );
    // It writes to a register, and then to a RAM.
    let run = |register: u32, bit: u32, ram: u32| {
        let mut mcu = Standalone::new(config()).unwrap();
        mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
        for (addr, word) in [(0x2000_0000, register), (0x2000_0004, bit), (0x2000_0008, ram)] {
            mcu.write(addr, Size::Word, word).unwrap();
        }
        let stop = mcu.advance_to(Time::from_us(100));
        (word(&mcu, 0x2000_000C), stop)
    };
    let banks = [(0x2001_0000, 3), (0x2002_FFFC, 4), (0x2003_0000, 5), (0x2004_3FFC, 6)];
    for (ram, bit) in banks {
        assert_eq!(run(0x4000_0220, 0, ram).1, Ok(Stop::Deadline), "{ram:#x}");
        assert_eq!(run(0x4000_0240, 0x78 & !(1 << bit), ram).1, Ok(Stop::Deadline), "{ram:#x}");
        let (done, stop) = run(0x4000_0240, 1 << bit, ram);
        assert_eq!(done, 1);
        let fault = stop.unwrap_err().to_string();
        assert!(fault.contains("a RAM whose clock is off in AHBCLKCTRL of SYSCON"), "{fault}");
        // At its Secure address too.
        assert!(run(0x4000_0240, 1 << bit, ram | 1 << 28).1.is_err());
    }
    assert_eq!(run(0x4000_0228, 1 << 6, 0x4010_0000).1, Ok(Stop::Deadline));
    assert!(run(0x4000_0220, 1 << 6, 0x4010_0000).1.is_err());
    for ram in [0x2000_FFFC, 0x0400_0000] {
        assert_eq!(run(0x4000_0240, 0x78, ram).1, Ok(Stop::Deadline), "{ram:#x}");
    }
}

/// Table 45: SRAM_CTRL2_RST. An access to a RAM in reset is a fault too, and so
/// is code in one without its clock.
#[test]
fn a_ram_in_reset_or_code_in_one_without_its_clock_is_a_fault() {
    let (_, stop) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x40000220
            movs r1, #0x10
            str r1, [r0]
            ldr r0, =0x40000120
            str r1, [r0]
            ldr r0, =0x20020000
            ldr r1, [r0]
            b .
        "
    ));
    let fault = stop.unwrap_err().to_string();
    assert!(fault.contains("a RAM that PRESETCTRL of SYSCON holds in reset"), "{fault}");
    let program = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x20010001
            bx r0
        "
    );
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    mcu.write(0x4000_0240, Size::Word, 1 << 3).unwrap();
    let fault = mcu.advance_to(Time::from_us(100)).unwrap_err().to_string();
    assert!(fault.contains("a RAM whose clock is off in AHBCLKCTRL of SYSCON"), "{fault}");
}

/// Tables 45 to 47 and 55 to 57: the registers read back, and AHBCLKCTRL0 has
/// FLASH and FMC set after reset, and SRAM_CTRL1 to 4 by the boot ROM, which
/// leaves ANALOG_CTRL of AHBCLKCTRL2 set too (section 11.3). "only zero
/// should be written" to a reserved bit. Without its clock the flash would not
/// run the program on.
#[test]
fn the_clock_and_reset_registers_read_back_and_refuse_reserved_bits() {
    let mut mcu = Standalone::new(config()).unwrap();
    for (addr, value) in [(0x4000_0200, 0x1F8), (0x4000_0204, 0), (0x4000_0208, 1 << 27)] {
        assert_eq!(mcu.read(addr, Size::Word), Ok(value), "{addr:#x}");
    }
    for (first, value) in [(0x4000_0200, 0x0CFF_E9FA), (0x4000_0100, 0x0CFC_E87A)] {
        mcu.write(first, Size::Word, value).unwrap();
        assert_eq!(mcu.read(first, Size::Word), Ok(value));
        mcu.write(first + 0x40, Size::Word, value & !0x180).unwrap();
        assert_eq!(mcu.read(first, Size::Word), Ok(value & 0x180));
    }
    for (addr, value, what) in [
        (0x4000_0220, 1 << 12, "a reserved bit"),
        (0x4000_0120, 1 << 16, "a reserved bit"),
        (0x4000_0240, 1 << 7, "the clock of the flash"),
        (0x4000_0120, 1 << 8, "the flash controller in reset"),
    ] {
        let fault = mcu.write(addr, Size::Word, value).unwrap_err().to_string();
        assert!(fault.contains("SYSCON") && fault.contains(what), "{addr:#x}: {fault}");
    }
    // They are "write-only".
    assert!(mcu.read(0x4000_0220, Size::Word).is_err());
}
