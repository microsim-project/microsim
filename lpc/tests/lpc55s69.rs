//! The LPC55S69 running small programs, against the user manual, UM11126 rev
//! 2.8.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_lpc::lpc55s69::{Config, Standalone, Stop, device};

fn config() -> Config {
    Config::new(device()).part("LPC55S69JBD100")
}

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
            .word 0x20020000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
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
            .word 0x30020000, main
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
            .word 0x20020000, main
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
/// Table 38 has AHBCLKCTRLSET0 at offset 0x220.
#[test]
fn a_register_without_a_model_is_a_fault_that_names_it() {
    let (_, stop) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20020000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x50000220
            mov r1, #1
            str r1, [r0]
            b .
        "
    ));
    let fault = stop.unwrap_err().to_string();
    assert!(fault.contains("SYSCON: AHBCLKCTRLSET0 is not modelled yet"), "{fault}");
}

/// Tables 5 and 6, and those of the peripherals' registers. The registers that
/// the functions of a Flexcomm interface have at one address are named
/// together.
#[test]
fn every_peripheral_names_its_registers_at_both_addresses() {
    let mut mcu = Standalone::new(config()).unwrap();
    let mut fault_at = |addr, size| mcu.read(addr, size).unwrap_err().to_string();
    let flexcomm = "FLEXCOMM0/I2C0/I2S0/SPI0/USART0";
    for (addr, name) in [
        (0x4000_1014, "IOCON: PIO0_5".to_owned()),
        (0x4008_C020, "GPIO: B1_0".to_owned()),
        (0x4008_E104, "GPIO: PIN1".to_owned()),
        (0x4008_6FF8, format!("{flexcomm}: PSELID")),
        (0x4008_6E00, format!("{flexcomm}: FIFOCFG")),
        (0x4009_F400, "FLEXCOMM8/SPI8: CFG".to_owned()),
        (0x400A_C000, "AHB_SECURE_CTRL: SEC_CTRL_FLASH_ROM_SLAVE_RULE".to_owned()),
    ] {
        for addr in [addr, addr | 1 << 28] {
            let fault = fault_at(addr, Size::Word);
            assert!(fault.contains(&format!("{name} is not modelled yet")), "{addr:#x}: {fault}");
        }
    }
    let fault = fault_at(0x4008_C021, Size::Byte);
    assert!(fault.contains("GPIO: B1_1 is not modelled yet"), "{fault}");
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
        (0x1009_FFFC, "the protected flash region"),
    ] {
        let fault = mcu.read(addr, Size::Word).unwrap_err().to_string();
        assert!(fault.contains(what), "{addr:#x}: {fault}");
    }
    assert_eq!(mcu.read(0x0009_D7FC, Size::Word), Ok(0xFFFF_FFFF));
}

/// Table 188, and ES_LPC55S6x rev 2.9 section 5.2, erratum ROM.7.
#[test]
fn an_image_that_the_boot_rom_does_not_start_is_a_fault() {
    for (header, what) in [
        ([0x2000_1000, 0x41, 4], "starting a signed image"),
        ([0x2000_1000, 0x41, 5], "starting an image with a CRC"),
        ([0x2000_1000, 0x41, 1], "a reserved image type"),
        ([0x2004_0000, 0x41, 0], "erratum ROM.7"),
        ([0xFFFF_FFFF; 3], "the flash has no image"),
    ] {
        let fault = fault_of(header);
        assert!(fault.contains("BOOT") && fault.contains(what), "{fault}");
    }
}

/// A reset by SYSRESETREQ starts the image again. The RAM, which it leaves as
/// it is, counts them here.
#[test]
fn a_software_reset_starts_the_program_again() {
    let (mcu, stop) = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20020000, main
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
            .word 0x20020000, main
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
