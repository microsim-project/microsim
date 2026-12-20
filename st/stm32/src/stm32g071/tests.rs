use microsim_asm::thumb_asm;
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;

/// DS12232 rev 5 table 2: 64 Kbytes of flash on the x8 parts and 128 on the
/// xB. RM0444 rev 6 table 7: 36 Kbytes of SRAM with the parity check off.
#[test]
fn a_part_has_the_flash_of_its_size() {
    let x8 = part("STM32G071G8U").unwrap();
    assert_eq!((x8.flash, x8.ram), ((0x0800_0000, 0x1_0000), (0x2000_0000, 0x9000)));
    assert_eq!(device().flash, (0x0800_0000, 0x2_0000));
}

/// DS12232 rev 5 section 4: the 28-pin and 32-pin packages come in a GP and
/// an N variant, and table 2 gives every combination of size and package.
/// The WLCSP25 and UFBGA64 parts are left out, as their pins are named by
/// ball.
#[test]
fn every_part_with_numbered_pins_is_described() {
    let parts = [
        "G8U", "GBU", "G8UN", "GBUN", "K8T", "KBT", "K8TN", "KBTN", "K8U", "KBU", "K8UN", "KBUN",
        "C8T", "CBT", "C8U", "CBU", "R8T", "RBT",
    ];
    for name in parts.map(|part| format!("STM32G071{part}")) {
        assert!(part(&name).is_ok(), "{name}");
    }
}

#[test]
fn a_part_the_chip_does_not_have_is_refused() {
    let error = part("STM32G071RCT").unwrap_err();
    assert_eq!(error.message, "STM32G071 has no part STM32G071RCT");
}

/// RM0444 rev 6 section 3.7.8: FLASH_OPTR reads 1 in its reserved bits 31,
/// 30 and 23. Table 17: the factory value of the others, bits 29 to 0, is
/// 1 1 1 1 1 1 X 1 1 1 1 1 1 1 1 1 1 1 1 1 1 0 1 0 1 0 1 0 1 0.
#[test]
fn the_option_bytes_are_as_shipped() {
    let [optr] = &device().options[..] else { panic!("one word of options") };
    assert_eq!(optr.shipped, 0xFFFF_FEAA);
}

/// RM0444 rev 6 section 5.4.1: RCC_CR resets to 0x0000_0500, HSI16 on and
/// undivided.
#[test]
fn the_core_starts_at_16_mhz() {
    assert_eq!(device().reset_hz, 16_000_000);
}

/// Run a program that loads a word from `addr`.
fn load_from(addr: u32) -> Result<(), Fault> {
    let mut mcu = Standalone::new(Config::new(device()).start_up(StartUp::Skip)).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r1, [r0]
            b .
        "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0] = addr;
    mcu.step()
}

/// The fault of `peripheral`, which has no model, at `register`.
fn no_model(peripheral: &str, register: &str, offset: u32) -> Result<(), Fault> {
    let fault = PeripheralFault::NoModel { register: Some(register.into()), offset };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

/// RM0444 rev 6 section 5.4.1: RCC_CR is at offset 0.
#[test]
fn a_peripheral_without_a_model_names_the_register() {
    assert_eq!(load_from(0x4002_1000), no_model("RCC", "CR", 0));
}

/// RM0444 rev 6 table 6: SYSCFG, VREFBUF and COMP share a block, SYSCFG's
/// ITLINE registers from 0x4001_0080 and COMP from 0x4001_0200. Section
/// 8.1.35: ITLINE0 at offset 0x80. Sections 17.3.1 and 18.6.1: VREFBUF_CSR
/// and COMP1_CSR at offset 0.
#[test]
fn peripherals_that_share_a_block_each_name_their_registers() {
    assert_eq!(load_from(0x4001_0080), no_model("SYSCFG", "ITLINE0", 0x80));
    assert_eq!(load_from(0x4001_0030), no_model("VREFBUF", "CSR", 0));
    assert_eq!(load_from(0x4001_0200), no_model("COMP", "COMP1_CSR", 0));
}

/// RM0444 rev 6 section 8.1.35: SYSCFG has no register from offset 0x04 to
/// 0x17. Without a block of its own, it answers only at its registers, and
/// an access between them reaches nothing.
#[test]
fn a_peripheral_without_a_block_answers_only_at_its_registers() {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::BadDataAddress { addr: 0x4001_0004 };
    assert_eq!(load_from(0x4001_0004), Err(Fault::Component { component, fault }));
}

/// RM0444 rev 6 table 7: 36 Kbytes of SRAM with the parity check off, as
/// shipped, and 32 Kbytes with it on. The smaller RAM is not modelled, so
/// RAM_PARITY_CHECK at 0, parity on (section 3.7.8), is refused.
#[test]
fn the_ram_parity_check_is_refused() {
    let error = Standalone::new(Config::new(device()).option("RAM_PARITY_CHECK", 0)).err();
    let why =
        "option RAM_PARITY_CHECK is 0b0, not 0b1 as shipped, and what it does is not modelled";
    let refused = microsim_core::chip::BuildError::Config { chip: PART.into(), why: why.into() };
    assert_eq!(error, Some(refused));
}
