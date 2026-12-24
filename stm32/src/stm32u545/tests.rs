use microsim_asm::thumb_asm;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Size;
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::CoreConfig;

/// The fault `fault` in U1, the chip as [`PART`].
fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    Fault::Component { component, fault }
}

/// The chip running the program `elf` from its first instruction, right at
/// power-on.
fn running(elf: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// Why the chip is not built as `config` has it.
fn refused(config: Config) -> String {
    match Standalone::new(config).err() {
        Some(BuildError::Config { why, .. }) => why,
        other => panic!("{other:?} is not a refused config"),
    }
}

/// RM0456 rev 7 table 45 and section 2.3.3: flash from 0x0800_0000, and SRAM1
/// and SRAM2 as 256 Kbytes from 0x2000_0000. DS14216 rev 5 table 2: 512 Kbytes
/// of flash.
#[test]
fn the_part_has_the_flash_and_sram_of_its_size() {
    assert_eq!(device().flash, (0x0800_0000, 0x8_0000));
    assert_eq!(device().ram, (0x2000_0000, 0x4_0000));
}

#[test]
fn a_part_the_chip_does_not_have_is_refused() {
    let error = part("STM32U545CCT").unwrap_err();
    assert_eq!(error.message, "STM32U545 has no part STM32U545CCT");
}

/// ES0587 rev 6: a Cortex-M33 r0p4. RM0456 rev 7 section 22.1: "4 bits of
/// interrupt priority used". DS14216 rev 5 section 3.1: with the FPU and the
/// DSP instructions.
#[test]
fn the_core_is_a_cortex_m33_with_the_fpu_and_16_priorities() {
    let CoreConfig::Armv8m(core) = device().core else { panic!("not an ARMv8-M core") };
    assert_eq!((core.cpuid, core.priority_bits), (0x410F_D214, 4));
    assert_eq!((core.dsp, core.fpu, core.mpu_regions), (true, true, 8));
}

/// RM0456 rev 7 section 22.2: "The SysTick timer calibration value (STCALIB)
/// is 0x3E8", for SysTick on "external clock (HCLK/8)". Table 186 lists the
/// interrupts.
#[test]
fn the_core_has_its_interrupts_and_a_systick_reference_clock() {
    let CoreConfig::Armv8m(core) = device().core else { panic!("not an ARMv8-M core") };
    assert_eq!((core.systick_divider, core.systick_calib), (Some(8), 0x3E8));
    assert_eq!(core.irq_count, 126);
}

/// The core's NVIC has up to 240 interrupts.
#[test]
fn a_core_with_more_interrupts_than_its_model_takes_is_refused() {
    let mut chip = crate::u5::stm32u545().unwrap();
    let microsim_desc::Core::Armv8m(core) = &mut chip.core else { panic!("not an ARMv8-M core") };
    core.interrupts = 241;
    let error = Description::new(Family::U5, &chip, PART).unwrap_err();
    assert_eq!(error.message, "STM32U545's core has 241 interrupts, but its model takes up to 240");
}

/// RM0456 rev 7 section 11.4: "The MSIS is used as system clock source after
/// startup from reset, configured at 4 MHz." DS14216 rev 5 table 83: that is
/// 3.98 to 4.06 MHz on a real chip.
#[test]
fn the_core_starts_on_the_msi_at_4_mhz() {
    let spin = thumb_asm!(".word 0x20001000, main\n .thumb_func\nmain:\n nop\n b main");
    let cycles_in_1_ms = |config: Config| {
        let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
        mcu.load(&parse_elf(spin, EM_ARM).unwrap()).unwrap();
        mcu.advance_to(microsim_core::sim::Time::from_ms(1)).unwrap();
        mcu.cpu.now()
    };
    let typical = cycles_in_1_ms(Config::new(device()).params(Param::Typical));
    assert!((3_997..=4_003).contains(&typical), "{typical} cycles");
    let fastest = cycles_in_1_ms(Config::new(device()).params(Param::Maximum));
    assert!((4_057..=4_063).contains(&fastest), "{fastest} cycles");
}

/// RM0456 rev 7 table 25: with TZEN, NBOOT0 and NSWBOOT0 as shipped and BOOT0
/// low, the core boots from the address in NSBOOTADD0, the flash. Table 3:
/// address 0 is for external memories, so nothing answers there.
#[test]
fn the_core_starts_in_the_flash_and_nothing_is_at_address_0() {
    let boot = Config::new(device()).option_value("NSBOOTADD0") << 7;
    let CoreConfig::Armv8m(core) = device().core else { panic!("not an ARMv8-M core") };
    assert_eq!((boot, core.init_vtor), (0x0800_0000, 0x0800_0000));
    let mut mcu = running(LOAD);
    mcu.cpu.r[0] = 0;
    let fault = ComponentFault::BadDataAddress { addr: 0 };
    assert_eq!(mcu.step(), Err(in_u1(fault)));
}

/// RM0456 rev 7 section 2.3.3: the core reaches SRAM1 and SRAM2 "through the
/// system bus, or through the C-bus depending on the selected address", at
/// 0x0A00_0000 by figure 3, and SRAM4 "through the system bus only", at
/// 0x2800_0000.
#[test]
fn sram1_and_sram2_are_on_the_c_bus_too_and_sram4_is_apart() {
    let mut mcu = running(LOAD);
    for (written, read, value) in [
        (0x2000_0100, 0x0A00_0100, 1),
        (0x2003_FFFC, 0x0A03_FFFC, 2),
        (0x0A03_0000, 0x2003_0000, 3),
        (0x2800_0000, 0x2800_0000, 4),
        (0x2800_3FFC, 0x2800_3FFC, 5),
    ] {
        mcu.write(written, Size::Word, value).unwrap();
        assert_eq!(mcu.read(read, Size::Word), Ok(value), "{read:#x}");
    }
    for addr in [0x0A04_0000, 0x2004_0000, 0x2800_4000] {
        let nothing = Err(in_u1(ComponentFault::BadDataAddress { addr }));
        assert_eq!(mcu.read(addr, Size::Word), nothing);
    }
}

/// RM0456 rev 7 tables 6 and 51 and figure 3 have more memories. With TZEN = 0
/// no document says what an access to a secure alias does.
#[test]
fn a_memory_without_a_model_and_a_secure_alias_fault_by_name() {
    let secure = ("secure alias", "an address for secure code, with TrustZone off");
    let mut mcu = running(LOAD);
    for (addr, (peripheral, what)) in [
        (0x0BF9_0000, ("system memory", "the bootloader in the system memory")),
        (0x0BFA_01FC, ("OTP", "the one-time programmable area")),
        (0x4000_AC00, ("FDCAN1 RAM", "the message RAM of the FDCAN1")),
        (0x4001_6BFC, ("USB RAM", "the packet memory of the USB")),
        (0x4003_6400, ("BKPSRAM", "the backup SRAM")),
        (0x0C00_0000, secure),
        (0x0E00_0000, secure),
        (0x3000_0000, secure),
        (0x3800_0000, secure),
        (0x5202_0000, secure),
    ] {
        let fault = PeripheralFault::Unmodelled { what };
        let refused = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
        assert_eq!(mcu.read(addr, Size::Word), Err(in_u1(refused.clone())), "{addr:#x}");
        assert_eq!(mcu.write(addr, Size::Word, 0), Err(in_u1(refused)), "{addr:#x}");
    }
}

/// TrustZone and other boot addresses are not modelled.
#[test]
fn options_that_are_not_modelled_are_refused() {
    for (option, value) in [("TZEN", 1), ("NSBOOTADD0", 0x40_0000), ("NSWBOOT0", 0)] {
        let why = refused(Config::new(device()).option(option, value));
        assert!(why.contains(option), "{why}");
    }
    let why = refused(Config::new(device()).option("IWDG_SW", 0));
    assert!(why.contains("the IWDG has no model"), "{why}");
}

/// A chip with an ARMv8-M core is not built around another core.
#[test]
fn the_chip_is_built_around_its_own_core_only() {
    let why = "its core is ARMv8-M: build it as a v8m::Mcu";
    let error = Some(BuildError::Config { chip: PART.into(), why: why.into() });
    assert_eq!(crate::Standalone::new(device()).err(), error);
    assert_eq!(microsim_arm::v7m::Standalone::new(device()).err(), error);
}

/// Loads a word from the address in r0.
const LOAD: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r1, [r0]
        b .
    "
);

/// Every register of every peripheral stops the run, on a read and on a write
/// of its width, with a fault that names the peripheral and the register.
#[test]
fn every_peripheral_register_faults_by_name() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, loads
            .thumb_func
        loads:
            ldrb r1, [r0]
            ldrh r1, [r0]
            ldr r1, [r0]
            strb r1, [r0]
            strh r1, [r0]
            str r1, [r0]
        "
    );
    let elf = parse_elf(elf, EM_ARM).unwrap();
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let mut registers = 0;
    for peripheral in &device().peripherals {
        for register in &peripheral.registers {
            // Registers at one address are one in different modes. The first
            // gives the name.
            let at = |other: &&microsim_desc::Register| other.address == register.address;
            let named = peripheral.registers.iter().find(at).unwrap();
            let width = match register.size {
                8 => 0,
                16 => 1,
                32 => 2,
                size => panic!("{} has {size} bits", register.name),
            };
            for instruction in [width, 3 + width] {
                mcu.load(&elf).unwrap();
                mcu.cpu.r[0] = register.address;
                mcu.cpu.pc += 2 * instruction;
                let fault = PeripheralFault::NoModel {
                    register: Some(named.name.clone()),
                    offset: register.address - peripheral.base,
                };
                let peripheral = peripheral.name.clone();
                let expected = ComponentFault::Peripheral { peripheral, fault };
                assert_eq!(mcu.step(), Err(in_u1(expected)), "{}", register.name);
            }
            registers += 1;
        }
    }
    assert!(registers > 1_000, "{registers} registers");
}
